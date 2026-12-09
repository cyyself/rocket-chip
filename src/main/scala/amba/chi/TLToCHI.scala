// See LICENSE.SiFive for license details.

package freechips.rocketchip.amba.chi

import chisel3._
import chisel3.util._

import org.chipsalliance.cde.config._
import org.chipsalliance.diplomacy.bundlebridge._
import org.chipsalliance.diplomacy.lazymodule._

import freechips.rocketchip.diplomacy.{AddressSet, RegionType, TransferSizes}
import freechips.rocketchip.resources.MemoryDevice
import freechips.rocketchip.tilelink.{CHIDirtyField, CHIDirtyKey, TLArbiter, TLBundleA, TLBundleB, TLBundleC, TLBundleD,
  TLBundleE, TLEdgeIn, TLManagerNode, TLMessages, TLPermissions, TLSlaveParameters, TLSlavePortParameters}
import freechips.rocketchip.util._

import TLToCHI._

/** @param address    memory behind the CHI ports
  * @param rnNodeID   node ID of the first RN-F; the others follow it
  * @param homeNodeID node ID of the Home Node; by default the one after the last RN-F
  * @param nAcquire   outstanding Acquires per data cache
  * @param nWriteBack outstanding voluntary Releases per data cache
  * @param nUncached  outstanding Gets and Puts
  * @param lCredits   L-Credits, and queue entries, per receive channel
  */
case class CHIPortParams(
  address:    Seq[AddressSet],
  bundle:     CHIBundleParameters = CHIBundleParameters(),
  rnNodeID:   Int = 0,
  homeNodeID: Option[Int] = None,
  nAcquire:   Int = 2,
  nWriteBack: Int = 4,
  nUncached:  Int = 8,
  lCredits:   Int = 4)
{
  require (isPow2(nAcquire) && isPow2(nWriteBack) && isPow2(nUncached))
  require (nAcquire + nWriteBack <= (1 << CHIWidths.txnID) && nUncached <= (1 << CHIWidths.txnID))
}

object TLToCHI {
  val LineBytes = 64
  val WordBytes = 8 // TileLink beat
  val NWords = LineBytes / WordBytes
  val CHIBeatBytes = 32
  val NCHIBeats = LineBytes / CHIBeatBytes
  val WordsPerCHIBeat = CHIBeatBytes / WordBytes

  def lineAddr(a: UInt): UInt = Cat(a >> log2Ceil(LineBytes), 0.U(log2Ceil(LineBytes).W))

  /** CHI data beat `i` of a line stored as 64-bit words */
  def chiBeat(words: Vec[UInt], i: UInt): UInt =
    VecInit(words.grouped(WordsPerCHIBeat).map(w => Cat(w.reverse)).toSeq)(i)

  /** CHI state after a TileLink Probe that was acknowledged with `param` */
  def stateAfterProbe(param: UInt): UInt = MuxLookup(param, CHIResp.I)(Seq(
    TLPermissions.TtoB -> CHIResp.SC,
    TLPermissions.BtoB -> CHIResp.SC,
    TLPermissions.TtoT -> CHIResp.UC))

  /** What a request needs to be sent again after a RetryAck */
  class Retry extends Bundle {
    val valid    = Bool() // got a RetryAck: needs a protocol credit
    val pCrdType = UInt(CHIWidths.pCrdType.W)
  }
}

/** What both kinds of RN-F share: building CHI messages, and the protocol credits for retried requests */
abstract class CHIRequestNode(val edge: TLEdgeIn, val bp: CHIPortParams)(implicit val p: Parameters) extends Module {
  val chiParams = bp.bundle
  require (edge.manager.beatBytes == WordBytes, s"TLToCHI needs a $WordBytes-byte wide bus")
  require (chiParams.dataBits == CHIBeatBytes * 8, s"TLToCHI needs ${CHIBeatBytes * 8}-bit CHI data")
  val addrBits = edge.bundle.addressBits

  class NodeIDs extends Bundle {
    val rn = UInt(chiParams.nodeIDBits.W)
    val hn = UInt(chiParams.nodeIDBits.W)
  }
  def ids: NodeIDs

  def mkReq(opcode: UInt, txnID: UInt, addr: UInt, expCompAck: Bool, allocate: Bool, retry: Retry): CHIREQ = {
    val r = WireInit(0.U.asTypeOf(new CHIREQ(chiParams)))
    r.tgtID := ids.hn
    r.srcID := ids.rn
    r.txnID := txnID
    r.opcode := opcode
    r.size := log2Ceil(LineBytes).U
    r.addr := addr
    r.allowRetry := !retry.valid
    r.pCrdType := Mux(retry.valid, retry.pCrdType, 0.U)
    r.memAttr := CHIMemAttr.EWA | CHIMemAttr.Cacheable | Mux(allocate, CHIMemAttr.Allocate, 0.U)
    r.snpAttr := true.B
    r.expCompAck := expCompAck
    r
  }

  def mkPCrdReturn(retry: Retry): CHIREQ = {
    val r = WireInit(0.U.asTypeOf(new CHIREQ(chiParams)))
    r.tgtID := ids.hn
    r.srcID := ids.rn
    r.opcode := CHIREQOpcode.PCrdReturn
    r.pCrdType := retry.pCrdType
    r
  }

  /** @param traceTag the TraceTag of the message that this one answers */
  def mkRsp(opcode: UInt, txnID: UInt, tgtID: UInt, resp: UInt, traceTag: Bool): CHIRSP = {
    val r = WireInit(0.U.asTypeOf(new CHIRSP(chiParams)))
    r.tgtID := tgtID
    r.srcID := ids.rn
    r.txnID := txnID
    r.opcode := opcode
    r.resp := resp
    r.traceTag := traceTag
    r
  }

  /** @param ccID     Addr[5:4] of the request or snoop that this data answers
    * @param corrupt  the data is known to be bad: RespErr = DERR
    * @param traceTag the TraceTag of the message that this one answers
    */
  def mkDat(opcode: UInt, txnID: UInt, tgtID: UInt, resp: UInt, ccID: UInt, beat: UInt, data: UInt, beValid: Bool,
            corrupt: Bool, traceTag: Bool): CHIDAT = {
    val d = WireInit(0.U.asTypeOf(new CHIDAT(chiParams)))
    d.tgtID := tgtID
    d.srcID := ids.rn
    d.txnID := txnID
    d.opcode := opcode
    d.resp := resp
    d.respErr := Mux(corrupt, CHIRespErr.DERR, CHIRespErr.OK)
    d.traceTag := traceTag
    d.ccID := ccID
    d.dataID := beat << log2Ceil(CHIBeatBytes / 16)
    d.be := Fill(chiParams.dataBits / 8, beValid)
    d.data := Mux(beValid, data, 0.U)
    d
  }
  def snpCCID(snp: CHISNP): UInt = snp.byteAddr(5, 4)
  /** The snoop is for a line that this RN-F may have: a Non-secure address in `bp.address`. Other snoops are answered with
    * SnpResp_I, as the RN-F never asks for such lines.
    */
  def snpOurs(snp: CHISNP): Bool = {
    val a = snp.byteAddr
    !snp.ns && (a >> addrBits) === 0.U && bp.address.map(_.contains(a(addrBits - 1, 0))).reduce(_ || _)
  }
  def snpLineAddr(snp: CHISNP): UInt = lineAddr(snp.byteAddr(addrBits - 1, 0))
  def datBeat(dat: CHIDAT): UInt = (dat.dataID >> log2Ceil(CHIBeatBytes / 16))(log2Ceil(NCHIBeats) - 1, 0)

  def snpNeedsToN(op: UInt): Bool = {
    import CHISNPOpcode._
    op.isOneOf(SnpUnique, SnpCleanInvalid, SnpMakeInvalid, SnpUniqueStash, SnpMakeInvalidStash)
  }
  def snpKeepsT(op: UInt): Bool = op === CHISNPOpcode.SnpCleanShared
  def snpDropsData(op: UInt): Bool = op.isOneOf(CHISNPOpcode.SnpMakeInvalid, CHISNPOpcode.SnpMakeInvalidStash)
  /** The Probe for a snoop. With RetToSrc the RN-F must return the data of any copy that it keeps, but a data cache gives no
    * data in a ProbeAck of a clean line; so it keeps none. (Giving up a clean line is as if it had been dropped silently.)
    */
  def probeParamFor(snp: CHISNP): UInt = MuxCase(TLPermissions.toB, Seq(
    (snpNeedsToN(snp.opcode) || snp.retToSrc) -> TLPermissions.toN,
    snpKeepsT(snp.opcode) -> TLPermissions.toT))
  def snpSupported(op: UInt): Bool = {
    import CHISNPOpcode._
    snpNeedsToN(op) || snpKeepsT(op) || op.isOneOf(SnpShared, SnpClean, SnpOnce, SnpNotSharedDirty)
  }

  /* A request answered with RetryAck is sent again, with AllowRetry = 0, once a protocol credit of its type has come.
   * The PCrdGrant may overtake the RetryAck, so credits are counted rather than matched with requests.
   */
  val pCrdGrant = Wire(Valid(UInt(CHIWidths.pCrdType.W)))
  val pCrdUse = Wire(Valid(UInt(CHIWidths.pCrdType.W)))
  // each request that got a RetryAck may be owed a credit, and the credit may come first
  private val maxRetried = (bp.nAcquire + bp.nWriteBack) max (2 * bp.nUncached)
  val pCrd = RegInit(VecInit.fill(1 << CHIWidths.pCrdType)(0.U(log2Ceil(2 * maxRetried + 1).W)))
  pCrd.zipWithIndex.foreach { case (n, i) =>
    n := n + (pCrdGrant.valid && pCrdGrant.bits === i.U) - (pCrdUse.valid && pCrdUse.bits === i.U)
  }
  def mayIssue(retry: Retry): Bool = !retry.valid || pCrd(retry.pCrdType) =/= 0.U

  /** Use up a protocol credit when one of `reqs`, of which at most one fires in a cycle, is sent for the second time */
  def connectPCrd(rsp: DecoupledIO[CHIRSP], reqs: Seq[(Bool, Retry)]): Unit = {
    pCrdGrant.valid := rsp.fire && rsp.bits.opcode === CHIRSPOpcode.PCrdGrant
    pCrdGrant.bits := rsp.bits.pCrdType
    pCrdUse.valid := reqs.map { case (fire, retry) => fire && retry.valid }.reduce(_ || _)
    pCrdUse.bits := Mux1H(reqs.map(_._1), reqs.map(_._2.pCrdType))
  }
}

/** The RN-F of one data cache.
  *
  * Acquire becomes ReadNotSharedDirty or ReadUnique, a voluntary Release becomes Evict or WriteBackFull, and a snoop becomes
  * a Probe.
  *
  * ==Forward progress==
  *
  * CHI demands that an RN-F answers snoops without waiting for its own requests. Rocket's data cache, however, takes no Probe
  * while it has a Release to send. If this module had no room for that Release until a WriteBackFull completes, then a snoop
  * would wait for that WriteBackFull, which the Home Node may hold until the snoop is answered. (It need not be a snoop to the
  * same cache: a Release that is refused also blocks the ProbeAcks of other caches, behind it on the bus.) Hence two rules:
  *
  *  1. A Release is never refused. A blocking data cache evicts at most one line per miss, before its Acquire. An Acquire is
  *     accepted only while a write-back entry is free; only a Release of this cache takes one, so the entry is still there
  *     for the cache's next miss. An Acquire may wait: the Home Node has not seen it, and the cache still takes Probes.
  *     A cache flush sends Releases without Acquires; but the cache sends no Release while it waits for a ReleaseAck. So the
  *     ReleaseAck of a Release that takes the last free entry waits until an entry is free again. That needs the Home Node
  *     to complete a WriteBackFull or Evict without waiting for snoops of other lines.
  *  2. A snoop that hits a write-back entry is answered from that entry at once, even if another snoop is waiting for its
  *     ProbeAck (the "fast path" below).
  */
class CHICachedRequestNode(edge: TLEdgeIn, bp: CHIPortParams, sinkBase: Int, probeSource: Int)(implicit p: Parameters)
  extends CHIRequestNode(edge, bp)
{
  import CHIREQOpcode.{Evict, ReadNotSharedDirty, ReadUnique, WriteBackFull}
  import CHIResp.{I, I_PD, PassDirty, UD_PD}

  val io = IO(new Bundle {
    val a = Flipped(Decoupled(new TLBundleA(edge.bundle)))
    val b = Decoupled(new TLBundleB(edge.bundle))
    val c = Flipped(Decoupled(new TLBundleC(edge.bundle)))
    val d = Decoupled(new TLBundleD(edge.bundle))
    val e = Flipped(Decoupled(new TLBundleE(edge.bundle)))
    val chi = new CHIRNFDecoupled(chiParams)
    val ids = Input(new NodeIDs)
  })
  def ids = io.ids

  // An Acquire. Its CHI TxnID is its index.
  class AcquireEntry extends Bundle {
    val valid       = Bool()
    val addr        = UInt(addrBits.W)
    val source      = UInt(edge.bundle.sourceBits.W)
    val needT       = Bool()
    val needReq     = Bool() // REQ to be sent
    val retry       = new Retry
    val datMask     = UInt(NCHIBeats.W)
    val needGrant   = Bool() // all CompData received, GrantData not yet sent
    val waitGack    = Bool() // GrantData sent, GrantAck not yet received
    val gotGack     = Bool() // GrantAck received (the cache sends it with the first GrantData beat)
    val needCompAck = Bool()
    val resp        = UInt(CHIWidths.resp.W)
    val corrupt     = Bool() // DERR or NDERR
    val denied      = Bool() // NDERR: the line was not given
    val traceTag    = Bool()
    val dbID        = UInt(CHIWidths.dbID.W)
    val home        = UInt(chiParams.nodeIDBits.W)
    val words       = Vec(NWords, UInt(64.W))
  }
  // A voluntary Release. Its CHI TxnID is nAcquire + its index.
  class WriteBackEntry extends Bundle {
    val valid    = Bool()
    val addr     = UInt(addrBits.W)
    val dirty    = Bool() // WriteBackFull, else Evict
    val filled   = Bool() // all ReleaseData beats received
    val needReq  = Bool()
    val retry    = new Retry
    val waitRsp  = Bool()
    val needData = Bool() // CompDBIDResp received, CopyBackWrData to be sent
    val dataBeat = UInt(log2Ceil(NCHIBeats).W)
    val snooped  = Bool() // a snoop has taken the line
    val corrupt  = Bool() // the cache said the data is bad
    val traceTag = Bool() // of the CompDBIDResp
    val dbID     = UInt(CHIWidths.dbID.W)
    val tgt      = UInt(chiParams.nodeIDBits.W)
    val words    = Vec(NWords, UInt(64.W))
  }
  val nAcq = bp.nAcquire
  val nWB = bp.nWriteBack
  val acq = RegInit(VecInit.fill(nAcq)(0.U.asTypeOf(new AcquireEntry)))
  val wb = RegInit(VecInit.fill(nWB)(0.U.asTypeOf(new WriteBackEntry)))
  val acqBits = log2Ceil(nAcq) max 1
  val wbBits = log2Ceil(nWB) max 1

  // The snoop that needs a Probe
  val sIdle :: sCheck :: sProbe :: sWaitAck :: sAfterProbe :: sResp :: Nil = Enum(6)
  val snpState = RegInit(sIdle)
  val snp = Reg(new CHISNP(chiParams))
  val snpLine = Reg(UInt(addrBits.W))
  val snpWithData = Reg(Bool())
  val snpResp = Reg(UInt(CHIWidths.resp.W))
  val snpBeat = RegInit(0.U(log2Ceil(NCHIBeats).W))
  val snpWords = Reg(Vec(NWords, UInt(64.W)))
  val snpProbeParam = Reg(UInt(3.W))
  val snpGotData = Reg(Bool())
  val snpCorrupt = Reg(Bool())
  val snpProbing = snpState.isOneOf(sProbe, sWaitAck, sAfterProbe)

  /* ---------------- A: Acquire ---------------- */
  val aLine = lineAddr(io.a.bits.address)
  val acqFree = VecInit(acq.map(!_.valid))
  val wbFree = VecInit(wb.map(!_.valid))
  val aConflict = (acq.map(e => e.valid && e.addr === aLine) ++ wb.map(e => e.valid && e.addr === aLine)).reduce(_ || _)
  val wbAllocNow = Wire(Bool()) // a Release takes a write-back entry in this cycle
  val aWBReady = PopCount(wbFree) > wbAllocNow.asUInt // rule 1
  io.a.ready := acqFree.asUInt.orR && !aConflict && aWBReady
  when (io.a.fire) {
    val e = acq(PriorityEncoder(acqFree))
    e := 0.U.asTypeOf(e)
    e.valid := true.B
    e.addr := aLine
    e.source := io.a.bits.source
    e.needT := io.a.bits.param =/= TLPermissions.NtoB
    e.needReq := true.B
  }
  assert (!io.a.valid || io.a.bits.opcode === TLMessages.AcquireBlock, "TLToCHI: only AcquireBlock is supported")

  /* ---------------- TXREQ ---------------- */
  val reqArb = Module(new Arbiter(new CHIREQ(chiParams), nAcq + nWB))
  for ((e, i) <- acq.zipWithIndex) {
    val in = reqArb.io.in(i)
    in.valid := e.valid && e.needReq && mayIssue(e.retry)
    in.bits := mkReq(Mux(e.needT, ReadUnique, ReadNotSharedDirty), i.U, e.addr, true.B, true.B, e.retry)
    when (in.fire) { e.needReq := false.B }
  }
  for ((e, j) <- wb.zipWithIndex) {
    val in = reqArb.io.in(nAcq + j)
    // Once a snoop has taken the line there is nothing to write back. If the Home Node has not seen the request, drop it. If
    // it has, with a RetryAck, then give back the protocol credit instead of sending the request again.
    val cancel = e.snooped
    in.valid := e.valid && e.needReq && e.filled && Mux(e.retry.valid, mayIssue(e.retry), !cancel)
    in.bits := Mux(cancel, mkPCrdReturn(e.retry),
      mkReq(Mux(e.dirty, WriteBackFull, Evict), (nAcq + j).U, e.addr, false.B, e.dirty, e.retry))
    when (in.fire) {
      e.needReq := false.B
      e.waitRsp := !cancel
      e.valid := !cancel
    }
    when (e.valid && e.needReq && e.filled && cancel && !e.retry.valid) { e.valid := false.B }
  }
  io.chi.txreq <> reqArb.io.out
  connectPCrd(io.chi.rxrsp, reqArb.io.in.map(_.fire).zip(acq.map(_.retry) ++ wb.map(_.retry)).toSeq)

  /* ---------------- RXDAT: CompData ---------------- */
  io.chi.rxdat.ready := true.B
  when (io.chi.rxdat.fire) {
    val dat = io.chi.rxdat.bits
    val e = acq(dat.txnID(acqBits - 1, 0))
    val beat = datBeat(dat)
    for (k <- 0 until WordsPerCHIBeat) {
      e.words(Cat(beat, k.U(log2Ceil(WordsPerCHIBeat).W))) := dat.data(64 * k + 63, 64 * k)
    }
    val newMask = e.datMask | UIntToOH(beat, NCHIBeats)
    e.datMask := newMask
    e.resp := dat.resp
    e.dbID := dat.dbID
    e.home := dat.homeNID
    e.corrupt := e.corrupt || dat.respErr === CHIRespErr.DERR || dat.respErr === CHIRespErr.NDERR
    e.denied := e.denied || dat.respErr === CHIRespErr.NDERR
    e.traceTag := dat.traceTag
    when (newMask.andR) { e.needGrant := true.B }
    assert (dat.opcode === CHIDATOpcode.CompData, "TLToCHI: unexpected RXDAT opcode %x", dat.opcode)
    assert (dat.txnID < nAcq.U && e.valid && !e.needReq && !e.needGrant, "TLToCHI: unexpected CompData, TxnID %x", dat.txnID)
    assert (CHIResp.state(dat.resp) === CHIResp.UC || !e.needT && CHIResp.state(dat.resp) === CHIResp.SC,
      "TLToCHI: unexpected CompData Resp %x", dat.resp)
  }

  /* ---------------- D: GrantData and ReleaseAck ---------------- */
  val relAckQ = Module(new Queue(new TLBundleD(edge.bundle), nWB + 2))
  val grant = Wire(Decoupled(new TLBundleD(edge.bundle)))
  val gBusy = RegInit(false.B)
  val gIdx = Reg(UInt(acqBits.W))
  val gBeat = RegInit(0.U(log2Ceil(NWords).W))
  val gCand = VecInit(acq.map(e => e.valid && e.needGrant && !(snpProbing && e.addr === snpLine)))
  val gSel = Mux(gBusy, gIdx, PriorityEncoder(gCand))
  val g = acq(gSel)
  grant.valid := gBusy || gCand.asUInt.orR
  grant.bits := edge.Grant(
    fromSink = sinkBase.U + gSel,
    toSource = g.source,
    lgSize = log2Ceil(LineBytes).U,
    capPermissions = Mux(CHIResp.state(g.resp) === CHIResp.SC, TLPermissions.toB, TLPermissions.toT),
    data = g.words(gBeat),
    denied = g.denied, // the cache does not keep the line; it still sends GrantAck, so the CompAck goes out
    corrupt = g.corrupt)
  grant.bits.user.lift(CHIDirtyKey).foreach(_ := CHIResp.passDirty(g.resp) && !g.denied)
  when (grant.fire) {
    val last = gBeat === (NWords - 1).U
    gBeat := gBeat + 1.U
    gIdx := gSel
    gBusy := !last
    when (last) {
      g.needGrant := false.B
      g.waitGack := true.B
    }
  }
  TLArbiter.lowest(edge, io.d, relAckQ.io.deq, grant)

  /* ---------------- E: GrantAck ---------------- */
  // CompAck allows the Home Node to snoop the line again, so it waits until the cache has the line.
  io.e.ready := true.B
  when (io.e.fire) {
    val e = acq((io.e.bits.sink - sinkBase.U)(acqBits - 1, 0))
    e.gotGack := true.B
    assert (e.valid && (e.waitGack || e.needGrant) && !e.gotGack, "TLToCHI: unexpected GrantAck")
  }
  for (e <- acq) {
    when (e.valid && e.waitGack && e.gotGack) {
      e.waitGack := false.B
      e.gotGack := false.B
      e.needCompAck := true.B
    }
  }

  /* ---------------- C: Release and ProbeAck ---------------- */
  val (cFirst, cLast, _, cCount) = edge.count(io.c)
  val cIsRelease = io.c.bits.opcode.isOneOf(TLMessages.Release, TLMessages.ReleaseData)
  val cHasData = edge.hasData(io.c.bits)
  val cLine = lineAddr(io.c.bits.address)
  val cToN = io.c.bits.param.isOneOf(TLPermissions.TtoN, TLPermissions.BtoN)
  val cNeedWB = cIsRelease && cToN
  val wbAllocIdx = PriorityEncoder(wbFree)
  val wbFillIdx = RegEnable(wbAllocIdx, io.c.fire && cFirst)
  // Rule 1 leaves a free entry for every Release: the check should never stall.
  val relReady = (!cFirst || !cNeedWB || wbFree.asUInt.orR) && (!cLast || relAckQ.io.enq.ready)
  io.c.ready := !cIsRelease || relReady
  wbAllocNow := io.c.fire && cFirst && cNeedWB
  when (wbAllocNow) {
    val e = wb(wbAllocIdx)
    e := 0.U.asTypeOf(e)
    e.valid := true.B
    e.addr := cLine
    e.dirty := cHasData
    e.filled := !cHasData
    e.needReq := true.B
  }
  when (io.c.fire && cNeedWB && cHasData) {
    val e = wb(Mux(cFirst, wbAllocIdx, wbFillIdx))
    e.words(cCount) := io.c.bits.data
    e.corrupt := Mux(cFirst, false.B, e.corrupt) || io.c.bits.corrupt
    when (cLast) { e.filled := true.B }
  }
  assert (!(io.c.valid && cIsRelease && cHasData && !cToN), "TLToCHI: ReleaseData that keeps a copy is not supported")
  assert (!(wbAllocNow && wb.map(e => e.valid && e.addr === cLine).reduce(_ || _)), "TLToCHI: second Release of a line")

  // Rule 1: hold the ReleaseAck of a Release that takes the last free entry
  val heldAck = RegInit(false.B)
  val heldSource = Reg(UInt(edge.bundle.sourceBits.W))
  val heldSize = Reg(UInt(edge.bundle.sizeBits.W))
  val relDone = io.c.fire && cIsRelease && cLast
  val hold = relDone && cNeedWB && PopCount(wbFree) <= wbAllocNow.asUInt
  val release = heldAck && wbFree.asUInt.orR
  relAckQ.io.enq.valid := relDone && !hold || release
  relAckQ.io.enq.bits := edge.ReleaseAck(Mux(release, heldSource, io.c.bits.source), Mux(release, heldSize, io.c.bits.size), false.B)
  relAckQ.io.enq.bits.user.lift(CHIDirtyKey).foreach(_ := false.B)
  when (hold) {
    heldAck := true.B
    heldSource := io.c.bits.source
    heldSize := io.c.bits.size
  }
  when (release && relAckQ.io.enq.ready) { heldAck := false.B }
  assert (!(heldAck && relDone), "TLToCHI: a Release while the cache waits for a ReleaseAck")

  when (io.c.fire && !cIsRelease) {
    assert (snpState === sWaitAck, "TLToCHI: unexpected ProbeAck")
    when (cFirst) {
      snpProbeParam := io.c.bits.param
      snpGotData := cHasData
    }
    when (cHasData) {
      snpWords(cCount) := io.c.bits.data
      snpCorrupt := Mux(cFirst, false.B, snpCorrupt) || io.c.bits.corrupt
    }
    when (cLast) { snpState := sAfterProbe }
  }

  /* ---------------- RXRSP ---------------- */
  io.chi.rxrsp.ready := true.B
  when (io.chi.rxrsp.fire) {
    import CHIRSPOpcode._
    val rsp = io.chi.rxrsp.bits
    val isAcq = rsp.txnID < nAcq.U
    val a = acq(rsp.txnID(acqBits - 1, 0))
    val w = wb((rsp.txnID - nAcq.U)(wbBits - 1, 0))
    when (rsp.opcode === CompDBIDResp) {
      w.waitRsp := false.B
      w.needData := true.B
      w.dataBeat := 0.U
      w.dbID := rsp.dbID
      w.tgt := rsp.srcID
      w.traceTag := rsp.traceTag
    }
    when (rsp.opcode === Comp) { w.valid := false.B }
    when (rsp.opcode === RetryAck) {
      val retry = Wire(new Retry)
      retry.valid := true.B
      retry.pCrdType := rsp.pCrdType
      when (isAcq) {
        a.needReq := true.B
        a.retry := retry
      }.otherwise {
        w.needReq := true.B
        w.waitRsp := false.B
        w.retry := retry
      }
    }
    val aOK = isAcq && a.valid && !a.needReq && a.datMask === 0.U && !a.needGrant
    val wOK = !isAcq && rsp.txnID < (nAcq + nWB).U && w.valid && w.waitRsp
    assert (rsp.opcode === PCrdGrant ||
      rsp.opcode === RetryAck && (aOK && !a.retry.valid || wOK && !w.retry.valid) ||
      rsp.opcode === CompDBIDResp && wOK && w.dirty ||
      rsp.opcode === Comp && wOK && !w.dirty, "TLToCHI: unexpected RXRSP opcode %x, TxnID %x", rsp.opcode, rsp.txnID)
  }

  /* ---------------- RXSNP, fast path: snoops answered from a write-back entry (rule 2) ---------------- */
  val hd = io.chi.rxsnp.bits
  val hdLine = snpLineAddr(hd)
  val hdHit = VecInit(wb.map(e => e.valid && e.addr === hdLine))
  val hdE = wb(PriorityEncoder(hdHit))
  val fBusy = RegInit(false.B)
  val fSnp = Reg(new CHISNP(chiParams))
  val fWithData = Reg(Bool())
  val fResp = Reg(UInt(CHIWidths.resp.W))
  val fBeat = RegInit(0.U(log2Ceil(NCHIBeats).W))
  val fWords = Reg(Vec(NWords, UInt(64.W)))
  val fCorrupt = Reg(Bool())
  val hdFast = snpOurs(hd) && hdHit.asUInt.orR && hdE.filled && !hdE.needData && !fBusy && !(snpState =/= sIdle && snpLine === hdLine)

  io.chi.rxsnp.ready := hdFast || snpState === sIdle
  when (io.chi.rxsnp.fire) {
    when (hdFast) {
      val give = hdE.dirty && !hdE.snooped && !snpDropsData(hd.opcode)
      fBusy := true.B
      fSnp := hd
      fWithData := give
      fResp := Mux(give, I_PD, I)
      fWords := hdE.words
      fCorrupt := hdE.corrupt
      fBeat := 0.U
      hdE.snooped := true.B
    }.otherwise {
      snp := hd
      snpLine := hdLine
      snpState := sCheck
    }
    assert (snpSupported(hd.opcode), "TLToCHI: unsupported snoop opcode %x", hd.opcode)
  }

  /* ---------------- B: snoops that need a Probe ---------------- */
  val wbHit = VecInit(wb.map(e => e.valid && e.addr === snpLine))
  val wbHitAny = wbHit.asUInt.orR
  val wbH = wb(PriorityEncoder(wbHit))
  val wbBusy = wbHitAny && (!wbH.filled || wbH.needData)
  val acqGranting = acq.map(e => e.valid && e.addr === snpLine && (e.needGrant || e.waitGack)).reduce(_ || _)

  def takeFromWB(): Unit = {
    val give = wbH.dirty && !wbH.snooped && !snpDropsData(snp.opcode)
    snpWithData := give
    snpResp := Mux(give, I_PD, I)
    snpWords := wbH.words
    snpCorrupt := wbH.corrupt
    wbH.snooped := true.B
  }

  when (snpState === sCheck && !snpOurs(snp)) {
    snpWithData := false.B
    snpResp := I
    snpState := sResp
  }.elsewhen (snpState === sCheck && !wbBusy && !acqGranting) {
    when (wbHitAny) {
      takeFromWB()
      snpState := sResp
    }.otherwise {
      snpState := sProbe
    }
    snpBeat := 0.U
  }

  io.b.valid := snpState === sProbe
  io.b.bits := edge.Probe(snpLine, probeSource.U, log2Ceil(LineBytes).U, probeParamFor(snp))._2
  when (io.b.fire) { snpState := sWaitAck }

  when (snpState === sAfterProbe && !wbBusy) {
    when (snpGotData) {
      val drop = snpDropsData(snp.opcode)
      snpWithData := !drop
      snpResp := Mux(drop, I, stateAfterProbe(snpProbeParam) | PassDirty)
    }.elsewhen (wbHitAny) { // the cache released the line before it got the Probe
      takeFromWB()
    }.otherwise {
      snpWithData := false.B
      snpResp := stateAfterProbe(snpProbeParam)
    }
    snpState := sResp
  }

  /* ---------------- TXRSP: SnpResp, CompAck ---------------- */
  val rspArb = Module(new Arbiter(new CHIRSP(chiParams), 2 + nAcq))
  rspArb.io.in(0).valid := snpState === sResp && !snpWithData
  rspArb.io.in(0).bits := mkRsp(CHIRSPOpcode.SnpResp, snp.txnID, snp.srcID, snpResp, snp.traceTag)
  when (rspArb.io.in(0).fire) { snpState := sIdle }
  rspArb.io.in(1).valid := fBusy && !fWithData
  rspArb.io.in(1).bits := mkRsp(CHIRSPOpcode.SnpResp, fSnp.txnID, fSnp.srcID, fResp, fSnp.traceTag)
  when (rspArb.io.in(1).fire) { fBusy := false.B }
  for ((e, i) <- acq.zipWithIndex) {
    val in = rspArb.io.in(2 + i)
    in.valid := e.valid && e.needCompAck
    in.bits := mkRsp(CHIRSPOpcode.CompAck, e.dbID, e.home, 0.U, e.traceTag)
    when (in.fire) {
      e.needCompAck := false.B
      e.valid := false.B
    }
  }
  io.chi.txrsp <> rspArb.io.out

  /* ---------------- TXDAT: SnpRespData, CopyBackWrData ---------------- */
  val datArb = Module(new Arbiter(new CHIDAT(chiParams), 2 + nWB))
  datArb.io.in(0).valid := snpState === sResp && snpWithData
  datArb.io.in(0).bits := mkDat(CHIDATOpcode.SnpRespData, snp.txnID, snp.srcID, snpResp, snpCCID(snp), snpBeat,
    chiBeat(snpWords, snpBeat), true.B, snpCorrupt, snp.traceTag)
  when (datArb.io.in(0).fire) {
    snpBeat := snpBeat + 1.U
    when (snpBeat === (NCHIBeats - 1).U) { snpState := sIdle }
  }
  datArb.io.in(1).valid := fBusy && fWithData
  datArb.io.in(1).bits := mkDat(CHIDATOpcode.SnpRespData, fSnp.txnID, fSnp.srcID, fResp, snpCCID(fSnp), fBeat,
    chiBeat(fWords, fBeat), true.B, fCorrupt, fSnp.traceTag)
  when (datArb.io.in(1).fire) {
    fBeat := fBeat + 1.U
    when (fBeat === (NCHIBeats - 1).U) { fBusy := false.B }
  }
  for ((e, j) <- wb.zipWithIndex) {
    val in = datArb.io.in(2 + j)
    in.valid := e.valid && e.needData
    in.bits := mkDat(CHIDATOpcode.CopyBackWrData, e.dbID, e.tgt, Mux(e.snooped, I, UD_PD), 0.U, e.dataBeat,
      chiBeat(e.words, e.dataBeat), !e.snooped, e.corrupt && !e.snooped, e.traceTag)
    when (in.fire) {
      e.dataBeat := e.dataBeat + 1.U
      when (e.dataBeat === (NCHIBeats - 1).U) {
        e.needData := false.B
        e.valid := false.B
      }
    }
  }
  io.chi.txdat <> datArb.io.out
}

/** The RN-F shared by all TileLink clients that do not take Probes: instruction caches, DMA and the debug module.
  *
  * A Get becomes ReadNotSharedDirty. A Put becomes ReadUnique, and its data is merged into the line. Right after that the line
  * is given back, with Evict if it is clean and WriteBackFull if it is dirty. A snoop in between is answered from the entry.
  */
class CHIUncachedRequestNode(edge: TLEdgeIn, bp: CHIPortParams)(implicit p: Parameters) extends CHIRequestNode(edge, bp) {
  import CHIREQOpcode.{Evict, ReadNotSharedDirty, ReadUnique, WriteBackFull}
  import CHIResp.{I, I_PD, UD_PD}

  val io = IO(new Bundle {
    val a = Flipped(Decoupled(new TLBundleA(edge.bundle)))
    val d = Decoupled(new TLBundleD(edge.bundle))
    val chi = new CHIRNFDecoupled(chiParams)
    val ids = Input(new NodeIDs)
  })
  def ids = io.ids

  // A Get or Put. The CHI TxnID of both of its requests is its index.
  class Entry extends Bundle {
    val valid       = Bool()
    val addr        = UInt(addrBits.W)
    val source      = UInt(edge.bundle.sourceBits.W)
    val size        = UInt(edge.bundle.sizeBits.W)
    val isPut       = Bool()
    val needReq     = Bool()
    val retry       = new Retry
    val datMask     = UInt(NCHIBeats.W)
    val dataValid   = Bool() // all CompData received
    val needTLResp  = Bool()
    val needCompAck = Bool()
    val denied      = Bool() // NDERR: the line was not given
    val corrupt     = Bool() // DERR: the data that was read is bad
    val traceTag    = Bool() // of the CompData
    val dbID        = UInt(CHIWidths.dbID.W)
    val home        = UInt(chiParams.nodeIDBits.W)
    val dirty       = Bool()
    val snooped     = Bool() // a snoop has taken the line
    val needRel     = Bool() // Evict or WriteBackFull to be sent
    val relRetry    = new Retry
    val evicted     = Bool() // Evict sent: the line may be stale, also when the Evict has to be sent again
    val waitRelRsp  = Bool()
    val needRelData = Bool()
    val relBeat     = UInt(log2Ceil(NCHIBeats).W)
    val relDbID     = UInt(CHIWidths.dbID.W)
    val relTgt      = UInt(chiParams.nodeIDBits.W)
    val relTraceTag = Bool() // of the CompDBIDResp
    val relDone     = Bool()
    val words       = Vec(NWords, UInt(64.W))
    val mask        = Vec(NWords, UInt(WordBytes.W))
  }
  val nU = bp.nUncached
  val idxBits = log2Ceil(nU) max 1
  val ent = RegInit(VecInit.fill(nU)(0.U.asTypeOf(new Entry)))
  // The data of the line is bad: a DERR read that the Put did not overwrite completely
  def badData(e: Entry): Bool = e.corrupt && !(e.isPut && e.mask.map(_.andR).reduce(_ && _))

  /* ---------------- A: Get, PutFullData, PutPartialData ---------------- */
  val (aFirst, aLast, _, aCount) = edge.count(io.a)
  val aIsPut = io.a.bits.opcode =/= TLMessages.Get
  val free = VecInit(ent.map(!_.valid))
  val conflict = ent.map(e => e.valid && lineAddr(e.addr) === lineAddr(io.a.bits.address)).reduce(_ || _)
  val allocIdx = PriorityEncoder(free)
  val fillIdx = RegEnable(allocIdx, io.a.fire && aFirst)
  io.a.ready := !aFirst || free.asUInt.orR && !conflict
  when (io.a.fire) {
    val e = ent(Mux(aFirst, allocIdx, fillIdx))
    when (aFirst) {
      e := 0.U.asTypeOf(e)
      e.valid := true.B
      e.addr := io.a.bits.address
      e.source := io.a.bits.source
      e.size := io.a.bits.size
      e.isPut := aIsPut
    }
    when (aIsPut) {
      val w = io.a.bits.address(log2Ceil(LineBytes) - 1, log2Ceil(WordBytes)) + aCount
      e.words(w) := io.a.bits.data
      e.mask(w) := io.a.bits.mask
    }
    when (aLast) { e.needReq := true.B }
  }
  assert (!io.a.valid || io.a.bits.opcode.isOneOf(TLMessages.Get, TLMessages.PutFullData, TLMessages.PutPartialData),
    "TLToCHI: unsupported A opcode %x", io.a.bits.opcode)

  /* ---------------- TXREQ: the read, then Evict or WriteBackFull ---------------- */
  val reqArb = Module(new Arbiter(new CHIREQ(chiParams), 2 * nU))
  for ((e, i) <- ent.zipWithIndex) {
    val rd = reqArb.io.in(i)
    rd.valid := e.valid && e.needReq && mayIssue(e.retry)
    rd.bits := mkReq(Mux(e.isPut, ReadUnique, ReadNotSharedDirty), i.U, lineAddr(e.addr), true.B, true.B, e.retry)
    when (rd.fire) { e.needReq := false.B }

    val rel = reqArb.io.in(nU + i)
    val cancel = e.snooped // as in CHICachedRequestNode
    rel.valid := e.valid && e.needRel && Mux(e.relRetry.valid, mayIssue(e.relRetry), !cancel)
    rel.bits := Mux(cancel, mkPCrdReturn(e.relRetry),
      mkReq(Mux(e.dirty, WriteBackFull, Evict), i.U, lineAddr(e.addr), false.B, e.dirty, e.relRetry))
    when (rel.fire) {
      e.needRel := false.B
      e.waitRelRsp := !cancel
      e.relDone := cancel
      e.evicted := !e.dirty
    }
    when (e.valid && e.needRel && cancel && !e.relRetry.valid) {
      e.needRel := false.B
      e.relDone := true.B
    }
    when (e.valid && e.dataValid && !e.needTLResp && !e.needCompAck && e.relDone) { e.valid := false.B }
  }
  io.chi.txreq <> reqArb.io.out
  connectPCrd(io.chi.rxrsp, reqArb.io.in.map(_.fire).zip(ent.map(_.retry) ++ ent.map(_.relRetry)).toSeq)

  /* ---------------- RXDAT: CompData, merged with the data of the Put ---------------- */
  io.chi.rxdat.ready := true.B
  when (io.chi.rxdat.fire) {
    val dat = io.chi.rxdat.bits
    val e = ent(dat.txnID(idxBits - 1, 0))
    val beat = datBeat(dat)
    for (j <- 0 until NCHIBeats; k <- 0 until WordsPerCHIBeat) {
      val w = WordsPerCHIBeat * j + k
      val m = FillInterleaved(8, e.mask(w))
      when (beat === j.U) { e.words(w) := (dat.data(64 * k + 63, 64 * k) & ~m) | (e.words(w) & m) }
    }
    val newMask = e.datMask | UIntToOH(beat, NCHIBeats)
    e.datMask := newMask
    e.dbID := dat.dbID
    e.home := dat.homeNID
    val denied = e.denied || dat.respErr === CHIRespErr.NDERR
    e.denied := denied
    e.corrupt := e.corrupt || dat.respErr === CHIRespErr.DERR
    e.traceTag := dat.traceTag
    when (newMask.andR) {
      e.dataValid := true.B
      e.needTLResp := true.B
      e.needCompAck := true.B
      // After NDERR there is no line: nothing to write back, and nothing to give to a snoop
      e.dirty := !denied && (e.isPut || CHIResp.passDirty(dat.resp))
      e.evicted := denied
    }
    assert (dat.opcode === CHIDATOpcode.CompData, "TLToCHI: unexpected RXDAT opcode %x", dat.opcode)
    assert (dat.txnID < nU.U && e.valid && !e.needReq && !e.dataValid, "TLToCHI: unexpected CompData, TxnID %x", dat.txnID)
    assert (CHIResp.state(dat.resp) === CHIResp.UC || !e.isPut && CHIResp.state(dat.resp) === CHIResp.SC,
      "TLToCHI: unexpected CompData Resp %x", dat.resp)
  }

  /* ---------------- RXRSP ---------------- */
  io.chi.rxrsp.ready := true.B
  when (io.chi.rxrsp.fire) {
    import CHIRSPOpcode._
    val rsp = io.chi.rxrsp.bits
    val e = ent(rsp.txnID(idxBits - 1, 0))
    val isRel = e.waitRelRsp
    when (rsp.opcode === CompDBIDResp) {
      e.waitRelRsp := false.B
      e.needRelData := true.B
      e.relBeat := 0.U
      e.relDbID := rsp.dbID
      e.relTgt := rsp.srcID
      e.relTraceTag := rsp.traceTag
    }
    when (rsp.opcode === Comp) {
      e.waitRelRsp := false.B
      e.relDone := true.B
    }
    when (rsp.opcode === RetryAck) {
      val retry = Wire(new Retry)
      retry.valid := true.B
      retry.pCrdType := rsp.pCrdType
      when (isRel) {
        e.waitRelRsp := false.B
        e.needRel := true.B
        e.relRetry := retry
      }.otherwise {
        e.needReq := true.B
        e.retry := retry
      }
    }
    val ok = rsp.txnID < nU.U && e.valid
    val rdOK = !e.needReq && e.datMask === 0.U && !e.retry.valid
    assert (rsp.opcode === PCrdGrant ||
      rsp.opcode === RetryAck && ok && Mux(isRel, !e.relRetry.valid, rdOK) ||
      rsp.opcode === CompDBIDResp && ok && isRel && e.dirty ||
      rsp.opcode === Comp && ok && isRel && !e.dirty, "TLToCHI: unexpected RXRSP opcode %x, TxnID %x", rsp.opcode, rsp.txnID)
  }

  /* ---------------- D: AccessAck, AccessAckData ---------------- */
  val dBusy = RegInit(false.B)
  val dIdx = Reg(UInt(idxBits.W))
  val dBeat = RegInit(0.U(log2Ceil(NWords).W))
  val dCand = VecInit(ent.map(e => e.valid && e.needTLResp))
  val dSel = Mux(dBusy, dIdx, PriorityEncoder(dCand))
  val de = ent(dSel)
  val dBeats1 = Mux(de.isPut, 0.U, UIntToOH1(de.size, log2Ceil(LineBytes)) >> log2Ceil(WordBytes)) // beats - 1
  val dWord = de.addr(log2Ceil(LineBytes) - 1, log2Ceil(WordBytes)) + dBeat
  io.d.valid := dBusy || dCand.asUInt.orR
  io.d.bits := Mux(de.isPut,
    edge.AccessAck(de.source, de.size, de.denied),
    edge.AccessAck(de.source, de.size, de.words(dWord), de.denied, de.denied || de.corrupt))
  io.d.bits.user.lift(CHIDirtyKey).foreach(_ := false.B)
  when (io.d.fire) {
    val last = dBeat === dBeats1
    dBeat := Mux(last, 0.U, dBeat + 1.U)
    dIdx := dSel
    dBusy := !last
    when (last) { de.needTLResp := false.B }
  }

  /* ---------------- RXSNP ---------------- */
  val sIdle :: sCheck :: sResp :: Nil = Enum(3)
  val snpState = RegInit(sIdle)
  val snp = Reg(new CHISNP(chiParams))
  val snpWithData = Reg(Bool())
  val snpResp = Reg(UInt(CHIWidths.resp.W))
  val snpBeat = RegInit(0.U(log2Ceil(NCHIBeats).W))
  val snpWords = Reg(Vec(NWords, UInt(64.W)))
  val snpCorrupt = Reg(Bool())

  io.chi.rxsnp.ready := snpState === sIdle
  when (io.chi.rxsnp.fire) {
    snp := io.chi.rxsnp.bits
    snpState := sCheck
    assert (snpSupported(io.chi.rxsnp.bits.opcode), "TLToCHI: unsupported snoop opcode %x", io.chi.rxsnp.bits.opcode)
  }
  val hitVec = VecInit(ent.map(e => e.valid && lineAddr(e.addr) === snpLineAddr(snp) && snpOurs(snp)))
  val hit = hitVec.asUInt.orR
  val h = ent(PriorityEncoder(hitVec))
  val holds = hit && h.dataValid && !h.snooped && !h.relDone && !h.evicted
  when (snpState === sCheck && !(hit && h.needRelData)) {
    val give = holds && !snpDropsData(snp.opcode) && (h.dirty || snp.retToSrc)
    snpWithData := give
    snpResp := Mux(give && h.dirty, I_PD, I)
    snpWords := h.words
    snpCorrupt := badData(h)
    when (holds) { h.snooped := true.B }
    snpBeat := 0.U
    snpState := sResp
  }

  /* ---------------- TXRSP: SnpResp, CompAck ---------------- */
  val rspArb = Module(new Arbiter(new CHIRSP(chiParams), 1 + nU))
  rspArb.io.in(0).valid := snpState === sResp && !snpWithData
  rspArb.io.in(0).bits := mkRsp(CHIRSPOpcode.SnpResp, snp.txnID, snp.srcID, snpResp, snp.traceTag)
  when (rspArb.io.in(0).fire) { snpState := sIdle }
  for ((e, i) <- ent.zipWithIndex) {
    val in = rspArb.io.in(1 + i)
    in.valid := e.valid && e.needCompAck
    in.bits := mkRsp(CHIRSPOpcode.CompAck, e.dbID, e.home, 0.U, e.traceTag)
    when (in.fire) {
      e.needCompAck := false.B
      e.needRel := true.B
    }
  }
  io.chi.txrsp <> rspArb.io.out

  /* ---------------- TXDAT: SnpRespData, CopyBackWrData ---------------- */
  val datArb = Module(new Arbiter(new CHIDAT(chiParams), 1 + nU))
  datArb.io.in(0).valid := snpState === sResp && snpWithData
  datArb.io.in(0).bits := mkDat(CHIDATOpcode.SnpRespData, snp.txnID, snp.srcID, snpResp, snpCCID(snp), snpBeat,
    chiBeat(snpWords, snpBeat), true.B, snpCorrupt, snp.traceTag)
  when (datArb.io.in(0).fire) {
    snpBeat := snpBeat + 1.U
    when (snpBeat === (NCHIBeats - 1).U) { snpState := sIdle }
  }
  for ((e, i) <- ent.zipWithIndex) {
    val in = datArb.io.in(1 + i)
    in.valid := e.valid && e.needRelData
    in.bits := mkDat(CHIDATOpcode.CopyBackWrData, e.relDbID, e.relTgt, Mux(e.snooped, I, UD_PD), 0.U, e.relBeat,
      chiBeat(e.words, e.relBeat), !e.snooped, badData(e) && !e.snooped, e.relTraceTag)
    when (in.fire) {
      e.relBeat := e.relBeat + 1.U
      when (e.relBeat === (NCHIBeats - 1).U) {
        e.needRelData := false.B
        e.relDone := true.B
      }
    }
  }
  io.chi.txdat <> datArb.io.out
}

/** Turns TileLink-C into CHI: a TileLink manager for `params.address` that has one CHI RN-F port for each client that takes
  * Probes (one per data cache), and one for all other clients together, which is the last.
  */
class TLToCHI(params: CHIPortParams, maxCachedClients: Int, beatBytes: Int)(implicit p: Parameters) extends LazyModule {
  private val device = new MemoryDevice

  val node = TLManagerNode(Seq(TLSlavePortParameters.v1(
    managers = Seq(TLSlaveParameters.v1(
      address            = params.address,
      resources          = device.reg,
      regionType         = RegionType.CACHED,
      executable         = true,
      supportsAcquireT   = TransferSizes(LineBytes, LineBytes),
      supportsAcquireB   = TransferSizes(LineBytes, LineBytes),
      supportsGet        = TransferSizes(1, LineBytes),
      supportsPutFull    = TransferSizes(1, LineBytes),
      supportsPutPartial = TransferSizes(1, LineBytes),
      mayDenyGet         = true,
      mayDenyPut         = true,
      fifoId             = None)),
    beatBytes      = beatBytes,
    endSinkId      = maxCachedClients * params.nAcquire,
    minLatency     = 1,
    responseFields = Seq(CHIDirtyField()))))

  private lazy val clients = node.edges.in.head.client.clients
  lazy val cachedClients = clients.filter(_.supports.probe)
  lazy val numRNs = cachedClients.size + 1

  val chiNode = BundleBridgeSource(() => Vec(numRNs, new CHIRNFPort(params.bundle)))

  lazy val module = new Impl
  class Impl extends LazyModuleImp(this) {
    val (in, edge) = node.in.head
    require (cachedClients.size <= maxCachedClients, s"TLToCHI: ${cachedClients.size} data caches, at most $maxCachedClients expected")

    val cached = cachedClients.zipWithIndex.map { case (c, i) =>
      Module(new CHICachedRequestNode(edge, params, i * params.nAcquire, c.sourceId.start)).suggestName(s"cached_$i")
    }
    val uncached = Module(new CHIUncachedRequestNode(edge, params))

    val nodeIDs = Seq.tabulate(numRNs)(i => params.rnNodeID + i)
    val homeNodeID = params.homeNodeID.getOrElse(params.rnNodeID + numRNs)
    require (!nodeIDs.contains(homeNodeID) && (homeNodeID +: nodeIDs).forall(_ < (1 << params.bundle.nodeIDBits)))
    for ((id, c) <- nodeIDs.zip(cachedClients.map(_.name) :+ clients.filterNot(_.supports.probe).map(_.name).mkString(", ")))
      println(s"CHI RN-F, node ID $id: $c")

    val rnIDs = cached.map(_.io.ids) :+ uncached.io.ids
    val rnCHI = cached.map(_.io.chi) :+ uncached.io.chi
    for (i <- 0 until numRNs) {
      rnIDs(i).rn := nodeIDs(i).U
      rnIDs(i).hn := homeNodeID.U
      val link = Module(new CHIRNFLink(params.bundle, params.lCredits))
      link.io.rn <> rnCHI(i)
      chiNode.bundle(i) <> link.io.port
    }

    // A and C: by source
    val aSel = cachedClients.map(_.sourceId.contains(in.a.bits.source))
    val aUncached = !aSel.foldLeft(false.B)(_ || _)
    for ((a, sel) <- (cached.map(_.io.a) :+ uncached.io.a).zip(aSel :+ aUncached)) {
      a.valid := in.a.valid && sel
      a.bits := in.a.bits
    }
    in.a.ready := Mux1H(aSel :+ aUncached, cached.map(_.io.a.ready) :+ uncached.io.a.ready)

    val cSel = cachedClients.map(_.sourceId.contains(in.c.bits.source))
    for ((c, sel) <- cached.map(_.io.c).zip(cSel)) {
      c.valid := in.c.valid && sel
      c.bits := in.c.bits
    }
    in.c.ready := Mux1H(cSel, cached.map(_.io.c.ready))

    // E: by sink
    for ((e, i) <- cached.map(_.io.e).zipWithIndex) {
      e.valid := in.e.valid && (in.e.bits.sink >> log2Ceil(params.nAcquire)) === i.U
      e.bits := in.e.bits
    }
    in.e.ready := true.B

    TLArbiter.robin(edge, in.b, cached.map(_.io.b): _*)
    TLArbiter.robin(edge, in.d, (cached.map(_.io.d) :+ uncached.io.d): _*)
  }
}
