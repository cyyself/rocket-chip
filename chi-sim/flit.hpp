// CHI Issue B flits as bit vectors. Written from the flit tables of the specification, independently of the Chisel code.
#pragma once
#include <cstdint>
#include <cstring>

struct Field { int lsb, width; constexpr int end() const { return lsb + width; } };
constexpr Field after(Field f, int width) { return {f.end(), width}; }

constexpr int NID = 7, ADDR = 48, REQ_RSVDC = 4, DAT_RSVDC = 4;   // as CHIBundleParameters

struct Flit {
  uint32_t w[12] = {};
  uint64_t get(Field f) const {
    uint64_t v = 0;
    for (int i = 0; i < f.width; i++) v |= (uint64_t)(w[(f.lsb + i) / 32] >> ((f.lsb + i) % 32) & 1) << i;
    return v;
  }
  Flit &set(Field f, uint64_t v) {
    for (int i = 0; i < f.width; i++) {
      uint32_t bit = 1u << ((f.lsb + i) % 32), &word = w[(f.lsb + i) / 32];
      word = (v >> i & 1) ? word | bit : word & ~bit;
    }
    return *this;
  }
};

namespace REQ {
constexpr Field qos{0, 4}, tgt = after(qos, NID), src = after(tgt, NID), txn = after(src, 8), returnNID = after(txn, NID),
  stashNIDValid = after(returnNID, 1), returnTxn = after(stashNIDValid, 8), op = after(returnTxn, 6), size = after(op, 3),
  addr = after(size, ADDR), ns = after(addr, 1), likelyShared = after(ns, 1), allowRetry = after(likelyShared, 1),
  order = after(allowRetry, 2), pCrdType = after(order, 4), memAttr = after(pCrdType, 4), snpAttr = after(memAttr, 1),
  lpID = after(snpAttr, 5), excl = after(lpID, 1), expCompAck = after(excl, 1), traceTag = after(expCompAck, 1),
  rsvdc = after(traceTag, REQ_RSVDC);
enum { PCrdReturn = 0x05, ReadUnique = 0x07, Evict = 0x0D, WriteBackFull = 0x1B, ReadNotSharedDirty = 0x26 };
}
namespace RSP {
constexpr Field qos{0, 4}, tgt = after(qos, NID), src = after(tgt, NID), txn = after(src, 8), op = after(txn, 4),
  respErr = after(op, 2), resp = after(respErr, 3), fwdState = after(resp, 3), dbid = after(fwdState, 8),
  pCrdType = after(dbid, 4), traceTag = after(pCrdType, 1);
enum { SnpResp = 1, CompAck = 2, RetryAck = 3, Comp = 4, CompDBIDResp = 5, PCrdGrant = 7 };
}
namespace SNP {
constexpr Field qos{0, 4}, src = after(qos, NID), txn = after(src, 8), fwdNID = after(txn, NID), fwdTxn = after(fwdNID, 8),
  op = after(fwdTxn, 5), addr = after(op, ADDR - 3), ns = after(addr, 1), doNotGoToSD = after(ns, 1),
  retToSrc = after(doNotGoToSD, 1), traceTag = after(retToSrc, 1);
enum { SnpShared = 1, SnpClean = 2, SnpOnce = 3, SnpNotSharedDirty = 4, SnpUnique = 7, SnpCleanShared = 8, SnpCleanInvalid = 9 };
}
namespace DAT {
constexpr Field qos{0, 4}, tgt = after(qos, NID), src = after(tgt, NID), txn = after(src, 8), homeNID = after(txn, NID),
  op = after(homeNID, 3), respErr = after(op, 2), resp = after(respErr, 3), dataSource = after(resp, 3),
  dbid = after(dataSource, 8), ccid = after(dbid, 2), dataid = after(ccid, 2), traceTag = after(dataid, 1),
  rsvdc = after(traceTag, DAT_RSVDC), be = after(rsvdc, 32);
constexpr int dataLsb = be.end();
enum { SnpRespData = 1, CopyBackWrData = 2, CompData = 4 };
inline void getData(const Flit &f, uint8_t *p) { for (int i = 0; i < 32; i++) p[i] = f.get({dataLsb + 8 * i, 8}); }
inline void setData(Flit &f, const uint8_t *p) { for (int i = 0; i < 32; i++) f.set({dataLsb + 8 * i, 8}, p[i]); }
}
constexpr int reqBits = REQ::rsvdc.end(), rspBits = RSP::traceTag.end(), snpBits = SNP::traceTag.end(), datBits = DAT::dataLsb + 256;

namespace Resp { enum { I = 0, SC = 1, UC = 2, SD = 3, PD = 4, UD_PD = 6 }; }
