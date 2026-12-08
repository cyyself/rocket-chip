// A CHI Issue B Home Node with memory, for simulation.
//
// It is the only other node: it serves the RN-Fs' requests from a flat memory and snoops them to keep their caches coherent.
// It has two further jobs:
//   * to behave in as many of the ways that CHI allows as possible, at random: the order and delay of everything, the L-Credits,
//     RetryAck, which of the legal snoops it uses and to whom, passing dirty data on to the requester, and snoops of its own;
//   * to check the RN-Fs: the fields of every flit, the cache states they claim, and that they never lose dirty data.
#pragma once
#include "flit.hpp"
#include <cstdio>
#include <cstdlib>
#include <cstdarg>
#include <deque>
#include <map>
#include <random>
#include <string>
#include <unordered_map>
#include <vector>

// Pointers to the signals of one channel of an RN-F port; flits are copied as little-endian words
struct Channel {
  uint8_t *flitv, *lcrdv;
  void *flit;
  size_t bytes;
};
struct Port {
  Channel txreq, txrsp, txdat, rxsnp, rxrsp, rxdat;
  uint8_t *txlinkactivereq, *txlinkactiveack, *rxlinkactivereq, *rxlinkactiveack, *rxsactive, *syscoreq, *syscoack;
};

class HomeNode {
 public:
  struct Options {
    unsigned seed = 1;
    int retry = 10;      // % of requests answered with RetryAck
    int snoop = 2;       // % of cycles with an unprovoked snoop transaction
    int broadcast = 30;  // % of transactions that snoop also RNs that have no copy
    int send = 70;       // % of cycles in which a flit that is ready to be sent is sent
    int latency = 40;    // at most this many cycles of memory latency
    bool fifo = false;   // start requests strictly in order of arrival
    uint64_t timeout = 200000;
  } opt;
  std::vector<uint8_t> mem;
  std::map<std::string, uint64_t> stats;
  int errors = 0;

  HomeNode(std::vector<Port> ports, uint64_t base, uint64_t size, Options o)
      : opt(o), mem(size), base(base), rng(o.seed), hn(ports.size()) {
    for (auto &p : ports) rns.emplace_back(p);
    for (auto &rn : rns)
      for (auto *c : {&rn.req, &rn.rsp, &rn.dat}) c->limit = 1 + rnd(15);
  }

  // Before the clock edge: look at the RN-Fs' outputs
  void sample() {
    for (auto &rn : rns) {
      rn.txReq = *rn.p.txlinkactivereq;
      rn.rxAck = *rn.p.rxlinkactiveack;
      rn.sysco = *rn.p.syscoreq;
      receive(rn.req, rn.p.txreq, REQ::op);
      receive(rn.rsp, rn.p.txrsp, RSP::op);
      receive(rn.dat, rn.p.txdat, DAT::op);
      for (auto [o, c] : {std::pair{&rn.osnp, &rn.p.rxsnp}, {&rn.orsp, &rn.p.rxrsp}, {&rn.odat, &rn.p.rxdat}}) {
        o->credits += *c->lcrdv;
        if (o->credits > 15) fail("RN%d gave more than 15 L-Credits", idx(rn));
      }
    }
  }

  // After the clock edge: one step of the protocol, then drive the RN-Fs' inputs
  void drive() {
    cycle++;
    for (auto &rn : rns) protocol(rn);
    startRequests();
    if (chance(opt.snoop)) startSnoop();
    for (auto it = txns.begin(); it != txns.end();) {
      Txn &t = it->second;
      advance(it->first, t);
      if (!t.done && cycle - t.since > opt.timeout) { fail("transaction %02x is stuck", it->first); t.since = cycle; }
      it = t.done ? (busy.erase(t.addr), txns.erase(it)) : std::next(it);
    }
    for (auto &rn : rns) {
      *rn.p.txlinkactiveack = rn.txReq;
      *rn.p.rxlinkactivereq = cycle > 10;
      *rn.p.rxsactive = 1;
      *rn.p.syscoack = rn.sysco && cycle > 30;
      for (auto [i, c] : {std::pair{&rn.req, &rn.p.txreq}, {&rn.rsp, &rn.p.txrsp}, {&rn.dat, &rn.p.txdat}}) {
        bool give = rn.txReq && rn.txAck && i->credits + (int)i->q.size() < i->limit && chance(opt.send);
        *c->lcrdv = give;
        i->credits += give;
      }
      bool run = rn.rxReq && rn.rxAck;
      for (auto [o, c] : {std::pair{&rn.osnp, &rn.p.rxsnp}, {&rn.orsp, &rn.p.rxrsp}, {&rn.odat, &rn.p.rxdat}}) send(*o, *c, run);
      rn.txAck = rn.txReq;
      rn.rxReq = cycle > 10;
    }
  }

  void report(FILE *f) {
    fprintf(f, "[chi] %d RN-Fs, %lu requests in flight, %d protocol errors\n", (int)rns.size(), txns.size(), errors);
    for (auto &[k, v] : stats) fprintf(f, "[chi]   %-32s %lu\n", k.c_str(), v);
  }

 private:
  struct In { std::deque<Flit> q; int credits = 0, limit = 4; };
  struct Out { std::deque<std::pair<uint64_t, Flit>> q; int credits = 0; };  // (earliest cycle, flit)
  struct RN {
    Port p;
    In req, rsp, dat;
    Out osnp, orsp, odat;
    bool txReq = false, txAck = false, rxReq = false, rxAck = false, sysco = false;
    int pcrd[16] = {};                   // protocol credits granted and not used
    std::map<int, int> inFlight;         // TxnIDs in use -> opcode
    RN(const Port &p) : p(p) {}
  };
  struct Request { int rn, txn, op; uint64_t addr, since; };
  enum State { SNOOP, MEMORY, WAIT_ACK, WAIT_DATA };
  struct Txn {
    int rn = -1, txn = 0, op = 0;        // rn < 0: a snoop of the home node's own
    uint64_t addr = 0, since = 0, ready = 0;
    State state = SNOOP;
    bool done = false, dirty = false;
    int snpOp = 0, ccid = 0;             // ccid: Addr[5:4] of the snoop
    std::map<int, int> wait;             // snooped RN -> data beats received
    int beats = 0;
    uint8_t data[64];
  };
  // What the RN-Fs hold, as far as the protocol goes. dirty: the RN-F whose copy is the only good one, as it was given dirty data
  struct Line { uint8_t st[8] = {}; int dirty = -1; };
  enum { I, S, U };

  uint64_t base, cycle = 0;
  std::mt19937_64 rng;
  int hn;
  std::vector<RN> rns;
  std::deque<Request> requests;
  std::map<int, Txn> txns;               // by DBID, which is also the TxnID of its snoops
  std::unordered_map<uint64_t, int> busy;
  std::unordered_map<uint64_t, Line> lines;
  std::deque<uint64_t> recent;

  uint64_t rnd(uint64_t n) { return rng() % n; }
  bool chance(int percent) { return (int)rnd(100) < percent; }
  int idx(const RN &rn) { return &rn - rns.data(); }
  uint8_t *at(uint64_t addr) { return &mem[addr - base]; }

  void fail(const char *fmt, ...) __attribute__((format(printf, 2, 3))) {
    va_list ap;
    va_start(ap, fmt);
    fprintf(stderr, "[chi] cycle %lu: PROTOCOL ERROR: ", cycle);
    vfprintf(stderr, fmt, ap);
    fprintf(stderr, "\n");
    va_end(ap);
    if (++errors >= 20) { report(stderr); exit(3); }
    if (errors == 1) dump();
  }
  void dump() {
    for (auto &[id, t] : txns)
      fprintf(stderr, "[chi]   transaction %02x: RN%d op %02x line %lx state %d, snoop op %x, waits for %zu RNs, since cycle %lu\n",
              id, t.rn, t.op, t.addr, t.state, t.snpOp, t.wait.size(), t.since);
    for (auto &r : requests) fprintf(stderr, "[chi]   waiting: RN%d op %02x line %lx, since cycle %lu\n", r.rn, r.op, r.addr, r.since);
  }

  void receive(In &in, const Channel &c, Field op) {
    if (!*c.flitv) return;
    if (in.credits == 0) fail("flit without an L-Credit");
    in.credits--;
    Flit f;
    memcpy(f.w, c.flit, c.bytes);
    if (f.get(op)) in.q.push_back(f);
  }
  void send(Out &o, const Channel &c, bool run) {
    *c.flitv = 0;
    if (!run || !o.credits || o.q.empty() || !chance(opt.send)) return;
    size_t i = chance(25) ? rnd(o.q.size()) : 0;   // any order is allowed
    if (o.q[i].first > cycle) return;
    memcpy(c.flit, o.q[i].second.w, c.bytes);
    *c.flitv = 1;
    o.credits--;
    o.q.erase(o.q.begin() + i);
  }

  void sendRsp(int rn, int op, int txn, int dbid, int pCrdType = 0, int delay = 0) {
    Flit f;
    f.set(RSP::tgt, rn).set(RSP::src, hn).set(RSP::txn, txn).set(RSP::op, op).set(RSP::dbid, dbid).set(RSP::pCrdType, pCrdType);
    rns[rn].orsp.q.push_back({cycle + delay, f});
  }

  /* ---------------- messages from an RN-F ---------------- */
  void protocol(RN &rn) {
    while (!rn.req.q.empty()) { onReq(rn, rn.req.q.front()); rn.req.q.pop_front(); }
    if (!rn.rsp.q.empty() && chance(opt.send)) { onRsp(rn, rn.rsp.q.front()); rn.rsp.q.pop_front(); }
    if (!rn.dat.q.empty() && chance(opt.send)) { onDat(rn, rn.dat.q.front()); rn.dat.q.pop_front(); }
  }

  void onReq(RN &rn, const Flit &f) {
    int i = idx(rn), op = f.get(REQ::op), txn = f.get(REQ::txn), type = f.get(REQ::pCrdType);
    uint64_t addr = f.get(REQ::addr);
    bool retryable = f.get(REQ::allowRetry);
    if ((int)f.get(REQ::src) != i || (int)f.get(REQ::tgt) != hn) fail("RN%d: REQ SrcID/TgtID", i);
    if (!retryable && --rn.pcrd[type] < 0) fail("RN%d: protocol credit of type %d used but not granted", i, type);
    if (op == REQ::PCrdReturn) { stats["REQ PCrdReturn"]++; return; }
    bool read = op == REQ::ReadNotSharedDirty || op == REQ::ReadUnique;
    if (!read && op != REQ::WriteBackFull && op != REQ::Evict) { fail("RN%d: REQ opcode %02x", i, op); return; }
    stats[read ? op == REQ::ReadUnique ? "REQ ReadUnique" : "REQ ReadNotSharedDirty" : op == REQ::Evict ? "REQ Evict" : "REQ WriteBackFull"]++;
    if (f.get(REQ::size) != 6 || (addr & 63) || f.get(REQ::ns) || f.get(REQ::order) || f.get(REQ::excl) || !f.get(REQ::snpAttr) ||
        f.get(REQ::memAttr) != (op == REQ::Evict ? 0x5 : 0xd) || f.get(REQ::expCompAck) != read || (retryable && type))
      fail("RN%d: REQ opcode %02x has a wrong field", i, op);
    if (addr < base || addr + 64 > base + mem.size()) { fail("RN%d: REQ address %lx", i, addr); return; }
    if (rn.inFlight.count(txn)) fail("RN%d: TxnID %02x is already in use", i, txn);
    if (retryable && chance(opt.retry)) {
      // the PCrdGrant may come before the RetryAck, or much later
      int t = rnd(16);
      rn.pcrd[t]++;
      stats["RetryAck"]++;
      sendRsp(i, RSP::RetryAck, txn, 0, t, rnd(20));
      sendRsp(i, RSP::PCrdGrant, 0, 0, t, rnd(100));
      return;
    }
    rn.inFlight[txn] = op;
    requests.push_back({i, txn, op, addr, cycle});
  }

  void onRsp(RN &rn, const Flit &f) {
    int i = idx(rn), op = f.get(RSP::op), id = f.get(RSP::txn);
    if ((int)f.get(RSP::src) != i || (int)f.get(RSP::tgt) != hn) fail("RN%d: RSP SrcID/TgtID", i);
    auto it = txns.find(id);
    if (it == txns.end()) { fail("RN%d: RSP opcode %x, unknown TxnID %02x", i, op, id); return; }
    Txn &t = it->second;
    if (op == RSP::CompAck) {
      if (t.state != WAIT_ACK || t.rn != i) fail("RN%d: unexpected CompAck", i);
      t.done = true;
    } else if (op == RSP::SnpResp) {
      snoopResponse(i, t, f.get(RSP::resp), false);
    } else fail("RN%d: RSP opcode %x", i, op);
  }

  void onDat(RN &rn, const Flit &f) {
    int i = idx(rn), op = f.get(DAT::op), id = f.get(DAT::txn), beat = f.get(DAT::dataid) / 2, resp = f.get(DAT::resp);
    if ((int)f.get(DAT::src) != i || (int)f.get(DAT::tgt) != hn) fail("RN%d: DAT SrcID/TgtID", i);
    if (f.get(DAT::homeNID) || f.get(DAT::dbid) || (f.get(DAT::dataid) & 1)) fail("RN%d: DAT opcode %x has a wrong field", i, op);
    auto it = txns.find(id);
    if (it == txns.end()) { fail("RN%d: DAT opcode %x, unknown TxnID %02x", i, op, id); return; }
    Txn &t = it->second;
    uint8_t d[32];
    DAT::getData(f, d);
    uint32_t be = f.get(DAT::be);
    if ((int)f.get(DAT::ccid) != (op == DAT::SnpRespData ? t.ccid : 0)) fail("RN%d: DAT opcode %x has a wrong CCID", i, op);
    if (op == DAT::SnpRespData) {
      if (t.state != SNOOP || !t.wait.count(i)) { fail("RN%d: unexpected SnpRespData", i); return; }
      if (be != ~0u) fail("RN%d: SnpRespData byte enables", i);
      if (resp & Resp::PD) memcpy(t.data + 32 * beat, d, 32);
      else if (memcmp(at(t.addr) + 32 * beat, d, 32)) fail("RN%d: clean data of line %lx differs from memory", i, t.addr);
      if (t.wait[i] & (1 << beat)) fail("RN%d: SnpRespData beat %d twice", i, beat);
      if ((t.wait[i] |= 1 << beat) == 3) snoopResponse(i, t, resp, true);
    } else if (op == DAT::CopyBackWrData) {
      if (t.state != WAIT_DATA || t.rn != i) { fail("RN%d: unexpected CopyBackWrData", i); return; }
      bool owned = lines[t.addr].st[i] == U;
      if (resp != (owned ? Resp::UD_PD : Resp::I) || be != (owned ? ~0u : 0))
        fail("RN%d: CopyBackWrData Resp %d, BE %08x for line %lx, which it %s", i, resp, be, t.addr, owned ? "owns" : "does not own");
      if (t.beats & (1 << beat)) fail("RN%d: CopyBackWrData beat %d twice", i, beat);
      memcpy(t.data + 32 * beat, d, 32);
      if ((t.beats |= 1 << beat) != 3) return;
      if (owned) {
        memcpy(at(t.addr), t.data, 64);
        Line &l = lines[t.addr];
        l.st[i] = I;
        l.dirty = -1;
      } else stats["CopyBackWrData after a snoop"]++;
      t.done = true;
    } else fail("RN%d: DAT opcode %x", i, op);
  }

  void snoopResponse(int i, Txn &t, int resp, bool withData) {
    if (t.state != SNOOP || !t.wait.count(i)) { fail("RN%d: unexpected SnpResp", i); return; }
    Line &l = lines[t.addr];
    int st = resp & 3, was = l.st[i];
    bool pd = resp & Resp::PD;
    bool toN = t.snpOp == SNP::SnpUnique || t.snpOp == SNP::SnpCleanInvalid;
    if (st == Resp::SD || (toN && st != Resp::I) || (st == Resp::UC && t.snpOp != SNP::SnpCleanShared))
      fail("RN%d: Resp %d to snoop %x", i, resp, t.snpOp);
    if (st > (was == U ? Resp::UC : was == S ? Resp::SC : Resp::I) || (pd && was != U) || (withData && was == I))
      fail("RN%d: Resp %d %s data for line %lx, held as %c", i, resp, withData ? "with" : "without", t.addr, "ISU"[was]);
    if (l.dirty == i && !pd) fail("RN%d: lost the dirty data of line %lx", i, t.addr);
    if (pd != withData && pd) fail("RN%d: SnpResp with PassDirty", i);
    stats[std::string("SnpResp") + (withData ? "Data_" : "_") + (st == Resp::I ? "I" : st == Resp::SC ? "SC" : "UC") + (pd ? "_PD" : "")]++;
    l.st[i] = st == Resp::I ? I : st == Resp::SC ? S : U;
    if (pd) { t.dirty = true; l.dirty = -1; }
    t.wait.erase(i);
  }

  /* ---------------- transactions ---------------- */
  int newID() {
    int id;
    do id = rnd(256); while (txns.count(id));
    return id;
  }

  void startRequests() {
    std::map<uint64_t, bool> skipped;
    for (auto it = requests.begin(); it != requests.end();) {
      Request r = *it;
      if (cycle - r.since > opt.timeout) { fail("RN%d: request for line %lx is stuck", r.rn, r.addr); it->since = cycle; }
      if (busy.count(r.addr) || skipped[r.addr] || txns.size() >= 64) {
        if (opt.fifo) return;
        skipped[r.addr] = true;   // requests for the same line stay in order
        ++it;
        continue;
      }
      it = requests.erase(it);
      int id = newID();
      busy[r.addr] = id;
      Txn &t = txns[id];
      t.rn = r.rn; t.txn = r.txn; t.op = r.op; t.addr = r.addr; t.since = cycle;
      begin(id, t);
    }
  }

  void begin(int id, Txn &t) {
    Line &l = lines[t.addr];
    int mine = l.st[t.rn];
    switch (t.op) {
      case REQ::WriteBackFull:
        if (mine == S) fail("RN%d: WriteBackFull of line %lx, held as S", t.rn, t.addr);
        t.state = WAIT_DATA;
        rns[t.rn].inFlight.erase(t.txn);
        sendRsp(t.rn, RSP::CompDBIDResp, t.txn, id);
        break;
      case REQ::Evict:
        if (l.dirty == t.rn) fail("RN%d: Evict loses the dirty data of line %lx", t.rn, t.addr);
        l.st[t.rn] = I;
        rns[t.rn].inFlight.erase(t.txn);
        sendRsp(t.rn, RSP::Comp, t.txn, id);
        t.done = true;
        break;
      default: {
        bool unique = t.op == REQ::ReadUnique;
        // a clean line may have been dropped silently
        if (l.dirty == t.rn) fail("RN%d: read of line %lx, whose dirty data it should have", t.rn, t.addr);
        static const int toB[] = {SNP::SnpNotSharedDirty, SNP::SnpNotSharedDirty, SNP::SnpShared, SNP::SnpClean, SNP::SnpUnique};
        static const int toN[] = {SNP::SnpUnique, SNP::SnpUnique, SNP::SnpCleanInvalid};
        t.snpOp = unique ? toN[rnd(3)] : toB[rnd(5)];
        snoop(id, t, unique || t.snpOp == SNP::SnpUnique ? S : U);
      }
    }
  }

  // Snoop every RN, other than the requester, that has the line in state `least` or above, and maybe all others
  void snoop(int id, Txn &t, int least) {
    Line &l = lines[t.addr];
    bool all = chance(opt.broadcast), ret = chance(50);
    t.ccid = rnd(4);
    for (int i = 0; i < (int)rns.size(); i++) {
      if (i == t.rn || (!all && l.st[i] < least)) continue;
      Flit f;
      f.set(SNP::src, hn).set(SNP::txn, id).set(SNP::op, t.snpOp).set(SNP::addr, (t.addr | t.ccid << 4) >> 3);
      f.set(SNP::doNotGoToSD, t.snpOp != SNP::SnpOnce && t.snpOp != SNP::SnpCleanShared);
      bool mayRet = t.snpOp != SNP::SnpCleanShared && t.snpOp != SNP::SnpCleanInvalid;
      f.set(SNP::retToSrc, ret && mayRet);
      ret = false;   // to one RN only
      rns[i].osnp.q.push_back({cycle + rnd(10), f});
      t.wait[i] = 0;
      stats["snoops"]++;
    }
    t.state = SNOOP;
  }

  void startSnoop() {
    if (recent.empty() || txns.size() >= 32) return;
    uint64_t addr = recent[rnd(recent.size())];
    if (busy.count(addr)) return;
    int id = newID();
    busy[addr] = id;
    Txn &t = txns[id];
    t.addr = addr; t.since = cycle;
    static const int ops[] = {SNP::SnpUnique, SNP::SnpCleanInvalid, SNP::SnpCleanShared, SNP::SnpOnce};
    t.snpOp = ops[rnd(4)];
    stats["snoops of the home node's own"]++;
    snoop(id, t, S);
  }

  void advance(int id, Txn &t) {
    if (t.done) return;
    if (t.state == SNOOP && t.wait.empty() && (t.rn < 0 || (t.op != REQ::WriteBackFull && t.op != REQ::Evict))) {
      if (t.rn < 0) {
        if (t.dirty) memcpy(at(t.addr), t.data, 64);
        t.done = true;
        return;
      }
      t.state = MEMORY;
      t.ready = cycle + rnd(opt.latency + 1);
    }
    if (t.state != MEMORY || cycle < t.ready) return;
    Line &l = lines[t.addr];
    bool others = false;
    for (int i = 0; i < (int)rns.size(); i++) others |= i != t.rn && l.st[i] != I;
    if (others && t.op == REQ::ReadUnique) fail("line %lx still held after it was invalidated", t.addr);
    if (!t.dirty) memcpy(t.data, at(t.addr), 64);
    int resp = others || (t.op != REQ::ReadUnique && chance(20)) ? Resp::SC : Resp::UC;
    if (t.dirty && resp == Resp::UC && chance(50)) {
      resp = Resp::UD_PD;                       // the requester is now responsible for the data
      l.dirty = t.rn;
      memset(at(t.addr), 0xd1, 64);             // and it better not lose it
      stats["CompData_UD_PD"]++;
    } else {
      if (t.dirty) memcpy(at(t.addr), t.data, 64);
      stats[resp == Resp::UC ? "CompData_UC" : "CompData_SC"]++;
    }
    l.st[t.rn] = resp == Resp::SC ? S : U;
    recent.push_back(t.addr);
    if (recent.size() > 64) recent.pop_front();
    int src = chance(30) ? (hn + 1 + rnd(100)) % 128 : hn;   // CompData may come from another node (DMT); HomeNID says who is the home
    bool swap = chance(50);
    for (int k = 0; k < 2; k++) {
      int beat = k ^ swap;
      Flit f;
      f.set(DAT::tgt, t.rn).set(DAT::src, src).set(DAT::txn, t.txn).set(DAT::homeNID, hn).set(DAT::op, DAT::CompData);
      f.set(DAT::resp, resp).set(DAT::dbid, id).set(DAT::dataid, beat * 2).set(DAT::be, ~0u);
      DAT::setData(f, t.data + 32 * beat);
      rns[t.rn].odat.q.push_back({cycle + rnd(10), f});
    }
    rns[t.rn].inFlight.erase(t.txn);
    t.state = WAIT_ACK;
  }
};
