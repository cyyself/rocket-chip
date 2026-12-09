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
  uint8_t *flitpend;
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
    int errors = 0;      // 1: reads of [base + 0xd00_0000, +1 MiB) get NDERR, of the next MiB DERR (chi-sim/sw/errtest.c)
    bool fifo = false;   // start requests strictly in order of arrival
    uint64_t timeout = 200000;
  } opt;
  std::vector<uint8_t> mem;
  std::map<std::string, uint64_t> stats;
  int errors = 0;

  HomeNode(std::vector<Port> ports, uint64_t base, uint64_t size, Options o)
      : opt(o), mem(size), base(base), rng(o.seed), hn(ports.size()) {
    for (auto &p : ports) rns.emplace_back(p);
    for (auto &rn : rns) {
      for (auto *c : {&rn.req, &rn.rsp, &rn.dat}) c->limit = 1 + rnd(15);
      rn.coDelay = 30 + rnd(200);
    }
  }

  // Before the clock edge: look at the RN-Fs' outputs
  void sample() {
    for (auto &rn : rns) {
      rn.txReq = *rn.p.txlinkactivereq;
      rn.rxAck = *rn.p.rxlinkactiveack;
      rn.sysco = *rn.p.syscoreq;
      int k = 0;
      for (auto *c : {&rn.p.txreq, &rn.p.txrsp, &rn.p.txdat}) {
        if (*c->flitv && !rn.pend[k]) fail("RN%d: flit without FLITPEND in the cycle before", idx(rn));
        rn.pend[k++] = *c->flitpend;
      }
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
      if (t.done) {
        auto b = busy.find(t.addr);
        if (b != busy.end() && b->second == it->first) busy.erase(b);   // a snoop of another line has no lock
        it = txns.erase(it);
      } else ++it;
    }
    for (auto &rn : rns) {
      *rn.p.txlinkactiveack = rn.txReq;
      *rn.p.rxlinkactivereq = cycle > 10;
      *rn.p.rxsactive = 1;
      *rn.p.syscoack = rn.sysco && cycle > rn.coDelay;
      rn.coherent |= *rn.p.syscoack;
      for (auto [i, c] : {std::pair{&rn.req, &rn.p.txreq}, {&rn.rsp, &rn.p.txrsp}, {&rn.dat, &rn.p.txdat}}) {
        bool give = rn.txReq && rn.txAck && i->credits + (int)i->q.size() < i->limit && chance(opt.send);
        *c->lcrdv = give;
        i->credits += give;
      }
      bool run = rn.rxReq && rn.rxAck;
      int k = 0;
      for (auto [o, c] : {std::pair{&rn.osnp, &rn.p.rxsnp}, {&rn.orsp, &rn.p.rxrsp}, {&rn.odat, &rn.p.rxdat}}) {
        *c->flitpend = 1;
        send(idx(rn), k++, *o, *c, run);
      }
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
    bool txReq = false, txAck = false, rxReq = false, rxAck = false, sysco = false, coherent = false, pend[3] = {};
    uint64_t coDelay = 30;               // SYSCOACK after this cycle
    int pcrd[16] = {};                   // protocol credits delivered and not used
    int owed[16] = {};                   // RetryAcks delivered and not answered with a retry or PCrdReturn
    std::map<int, int> inFlight;         // TxnIDs in use -> opcode
    RN(const Port &p) : p(p) {}
  };
  struct Request { int rn, txn, op; uint64_t addr, since; };
  enum State { SNOOP, MEMORY, WAIT_ACK, WAIT_DATA };
  struct Txn {
    int rn = -1, txn = 0, op = 0;        // rn < 0: a snoop of the home node's own
    uint64_t addr = 0, since = 0, ready = 0;
    State state = SNOOP;
    bool done = false, dirty = false, corrupt = false;  // corrupt: the dirty data came with DERR
    bool nsSnoop = false;                // NS of the snoop
    bool foreign = false;                // a snoop of a line that the RN-Fs never asked for (Non-secure, or another address)
    bool rspSent = false;                // CompDBIDResp delivered
    int delivered = 0;                   // CompData beats delivered
    int snpOp = 0, ccid = 0;             // ccid: Addr[5:4] of the snoop
    std::map<int, int> wait;             // snooped RN -> data beats received
    std::map<int, bool> ret;             // snooped RN -> RetToSrc
    std::map<int, int> datResp;          // snooped RN -> Resp of its first SnpRespData beat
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
  std::unordered_map<uint64_t, bool> fixed;   // lines of the DERR region that were written with good data

  // opt.errors: the error that a read of the line gets
  int readError(uint64_t a) {
    if (!opt.errors) return 0;
    uint64_t o = a - base;
    if (o >= 0xd000000 && o < 0xd100000) return 3;                      // NDERR
    if (o >= 0xd100000 && o < 0xd200000 && !fixed[a]) return 2;          // DERR
    return 0;
  }
  // New data for the line, with or without DERR
  void written(uint64_t a, bool corrupt) {
    if (corrupt && !(opt.errors && a - base >= 0xd100000 && a - base < 0xd200000))
      fail("DERR for line %lx, which was never read with an error", a);
    else if (opt.errors) fixed[a] = !corrupt;
  }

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
  void send(int rn, int kind, Out &o, const Channel &c, bool run) {
    *c.flitv = 0;
    if (!run || !o.credits || o.q.empty() || !chance(opt.send)) return;
    size_t i = chance(25) ? rnd(o.q.size()) : 0;   // any order is allowed
    if (o.q[i].first > cycle) return;
    memcpy(c.flit, o.q[i].second.w, c.bytes);
    *c.flitv = 1;
    o.credits--;
    delivered(rn, kind, o.q[i].second);
    o.q.erase(o.q.begin() + i);
  }
  // What the RN-F may do once it has a message: the checks go by what was sent, not by what is still queued
  void delivered(int i, int kind, const Flit &f) {
    RN &rn = rns[i];
    if (kind == 1) {
      int op = f.get(RSP::op), type = f.get(RSP::pCrdType);
      if (op == RSP::RetryAck) rn.owed[type]++;
      if (op == RSP::PCrdGrant) rn.pcrd[type]++;
      if (op == RSP::Comp || op == RSP::CompDBIDResp) {
        rn.inFlight.erase(f.get(RSP::txn));
        auto it = txns.find(f.get(RSP::dbid));
        if (it != txns.end()) it->second.rspSent = true;
      }
    } else if (kind == 2) {
      auto it = txns.find(f.get(DAT::dbid));
      if (it != txns.end() && (it->second.delivered |= 1 << (f.get(DAT::dataid) / 2)) == 3) rn.inFlight.erase(f.get(DAT::txn));
    }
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
    if (!rn.coherent) fail("RN%d: REQ before SYSCOACK", i);
    if (!retryable && --rn.owed[type] < 0) fail("RN%d: AllowRetry = 0 or PCrdReturn, but no RetryAck of type %d", i, type);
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
      if (t.state != WAIT_ACK || t.rn != i || t.delivered != 3) fail("RN%d: unexpected CompAck", i);
      t.done = true;
    } else if (op == RSP::SnpResp) {
      snoopResponse(i, t, f.get(RSP::resp), false);
    } else fail("RN%d: RSP opcode %x", i, op);
  }

  void onDat(RN &rn, const Flit &f) {
    int i = idx(rn), op = f.get(DAT::op), id = f.get(DAT::txn), beat = f.get(DAT::dataid) / 2, resp = f.get(DAT::resp);
    if ((int)f.get(DAT::src) != i || (int)f.get(DAT::tgt) != hn) fail("RN%d: DAT SrcID/TgtID", i);
    if (f.get(DAT::homeNID) || f.get(DAT::dbid) || (f.get(DAT::dataid) & 1) || (f.get(DAT::respErr) & 1))
      fail("RN%d: DAT opcode %x has a wrong field", i, op);
    bool derr = f.get(DAT::respErr) == 2;
    auto it = txns.find(id);
    if (it == txns.end()) { fail("RN%d: DAT opcode %x, unknown TxnID %02x", i, op, id); return; }
    Txn &t = it->second;
    uint8_t d[32];
    DAT::getData(f, d);
    uint32_t be = f.get(DAT::be);
    if ((int)f.get(DAT::ccid) != (op == DAT::SnpRespData ? t.ccid : 0)) fail("RN%d: DAT opcode %x has a wrong CCID", i, op);
    if (op == DAT::SnpRespData) {
      if (t.state != SNOOP || !t.wait.count(i) || t.foreign) { fail("RN%d: unexpected SnpRespData", i); return; }
      if (be != ~0u) fail("RN%d: SnpRespData byte enables", i);
      if (t.wait[i] == 0) t.datResp[i] = resp;
      else if (t.datResp[i] != resp) fail("RN%d: SnpRespData beats with Resp %d and %d", i, t.datResp[i], resp);
      if (derr && !(resp & Resp::PD)) fail("RN%d: DERR in clean SnpRespData", i);
      t.corrupt |= derr;
      if (resp & Resp::PD) memcpy(t.data + 32 * beat, d, 32);
      else if (memcmp(at(t.addr) + 32 * beat, d, 32)) fail("RN%d: clean data of line %lx differs from memory", i, t.addr);
      if (t.wait[i] & (1 << beat)) fail("RN%d: SnpRespData beat %d twice", i, beat);
      if ((t.wait[i] |= 1 << beat) == 3) snoopResponse(i, t, resp, true);
    } else if (op == DAT::CopyBackWrData) {
      if (t.state != WAIT_DATA || t.rn != i || !t.rspSent) { fail("RN%d: unexpected CopyBackWrData", i); return; }
      bool owned = lines[t.addr].st[i] == U;
      if (resp != (owned ? Resp::UD_PD : Resp::I) || be != (owned ? ~0u : 0))
        fail("RN%d: CopyBackWrData Resp %d, BE %08x for line %lx, which it %s", i, resp, be, t.addr, owned ? "owns" : "does not own");
      if (t.beats & (1 << beat)) fail("RN%d: CopyBackWrData beat %d twice", i, beat);
      if (!owned) for (int k = 0; k < 32; k++) if (d[k]) { fail("RN%d: CopyBackWrData_I with data", i); break; }
      if (!owned && derr) fail("RN%d: CopyBackWrData_I with DERR", i);
      t.corrupt |= derr;
      memcpy(t.data + 32 * beat, d, 32);
      if ((t.beats |= 1 << beat) != 3) return;
      if (owned) {
        memcpy(at(t.addr), t.data, 64);
        written(t.addr, t.corrupt);
        Line &l = lines[t.addr];
        l.st[i] = I;
        l.dirty = -1;
      } else stats["CopyBackWrData after a snoop"]++;
      t.done = true;
    } else fail("RN%d: DAT opcode %x", i, op);
  }

  void snoopResponse(int i, Txn &t, int resp, bool withData) {
    if (t.state != SNOOP || !t.wait.count(i)) { fail("RN%d: unexpected SnpResp", i); return; }
    if (t.foreign) {
      if (resp != Resp::I || withData) fail("RN%d: Resp %d to a snoop of a line that it never asked for", i, resp);
      stats["SnpResp_I to a snoop of another line"]++;
      t.wait.erase(i);
      return;
    }
    Line &l = lines[t.addr];
    int st = resp & 3, was = l.st[i];
    bool pd = resp & Resp::PD;
    bool toN = t.snpOp == SNP::SnpUnique || t.snpOp == SNP::SnpCleanInvalid;
    if (st == Resp::SD || (toN && st != Resp::I) || (st == Resp::UC && t.snpOp != SNP::SnpCleanShared && t.snpOp != SNP::SnpOnce))
      fail("RN%d: Resp %d to snoop %x", i, resp, t.snpOp);
    if (st > (was == U ? Resp::UC : was == S ? Resp::SC : Resp::I) || (pd && was != U) || (withData && was == I))
      fail("RN%d: Resp %d %s data for line %lx, held as %c", i, resp, withData ? "with" : "without", t.addr, "ISU"[was]);
    if (l.dirty == i && !pd) fail("RN%d: lost the dirty data of line %lx", i, t.addr);
    if (pd != withData && pd) fail("RN%d: SnpResp with PassDirty", i);
    // RetToSrc: a copy that the RN-F keeps has to come with its data (it may give up the copy instead)
    if (t.ret[i] && was != I && st != Resp::I && !withData) fail("RN%d: kept line %lx without returning it, with RetToSrc", i, t.addr);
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
        sendRsp(t.rn, RSP::CompDBIDResp, t.txn, id);
        break;
      case REQ::Evict:
        if (l.dirty == t.rn) fail("RN%d: Evict loses the dirty data of line %lx", t.rn, t.addr);
        l.st[t.rn] = I;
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
      f.set(SNP::traceTag, rnd(2));
      bool mayRet = t.snpOp != SNP::SnpCleanShared && t.snpOp != SNP::SnpCleanInvalid;
      f.set(SNP::retToSrc, ret && mayRet);
      f.set(SNP::ns, t.nsSnoop);
      t.ret[i] = ret && mayRet;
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
    if (chance(10)) {
      // The same line with NS = 1, or the line above 4 GiB, or outside of memory: no RN-F may have such a line
      int id = newID();
      Txn &t = txns[id];
      t.since = cycle;
      t.foreign = true;
      t.snpOp = SNP::SnpUnique;
      int v = rnd(3);
      t.nsSnoop = v == 0;
      t.addr = v == 1 ? addr | 1ull << (40 + rnd(8)) : v == 2 ? addr & 0xffc0 : addr;
      snoop(id, t, I);
      stats["snoops of other lines"]++;
      return;
    }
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
        if (t.dirty && !t.foreign) {
          memcpy(at(t.addr), t.data, 64);
          written(t.addr, t.corrupt);
        }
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
    if (t.dirty) written(t.addr, t.corrupt);   // the data that a snoop returned, with or without DERR
    int err = readError(t.addr);
    if (err == 3) {
      // NDERR: the requester gets nothing; it must neither write the line back nor give it to a snoop
      if (t.dirty) memcpy(at(t.addr), t.data, 64);
      memset(t.data, 0, 64);
      stats["CompData NDERR"]++;
    } else if (t.dirty && resp == Resp::UC && !err && chance(50)) {
      resp = Resp::UD_PD;                       // the requester is now responsible for the data
      l.dirty = t.rn;
      memset(at(t.addr), 0xd1, 64);             // and it better not lose it
      stats["CompData_UD_PD"]++;
    } else {
      if (t.dirty) memcpy(at(t.addr), t.data, 64);
      stats[err ? "CompData DERR" : resp == Resp::UC ? "CompData_UC" : "CompData_SC"]++;
    }
    if (err != 3) l.st[t.rn] = resp == Resp::SC ? S : U;
    recent.push_back(t.addr);
    if (recent.size() > 64) recent.pop_front();
    int src = chance(30) ? (hn + 1 + rnd(100)) % 128 : hn;   // CompData may come from another node (DMT); HomeNID says who is the home
    bool swap = chance(50);
    for (int k = 0; k < 2; k++) {
      int beat = k ^ swap;
      Flit f;
      f.set(DAT::tgt, t.rn).set(DAT::src, src).set(DAT::txn, t.txn).set(DAT::homeNID, hn).set(DAT::op, DAT::CompData);
      f.set(DAT::resp, resp).set(DAT::dbid, id).set(DAT::dataid, beat * 2).set(DAT::be, ~0u).set(DAT::respErr, err);
      DAT::setData(f, t.data + 32 * beat);
      rns[t.rn].odat.q.push_back({cycle + rnd(10), f});
    }
    t.state = WAIT_ACK;
  }
};
