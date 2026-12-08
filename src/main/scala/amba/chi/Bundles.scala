// See LICENSE.SiFive for license details.

package freechips.rocketchip.amba.chi

import chisel3._
import chisel3.util._

/** A CHI Issue B flit. On the link it is one bit vector, with the fields in the order of `fields`. */
abstract class CHIFlit(val params: CHIBundleParameters) extends Bundle {
  def opcode: UInt

  /** All fields in the order of the specification's flit tables: least significant first */
  def fields: Seq[UInt]

  def pack: UInt = {
    require (fields.map(_.getWidth).sum == getWidth, s"$className: fields does not list every field once")
    Cat(fields.reverse)
  }

  def unpack(flit: UInt): Unit = {
    fields.foldLeft(0) { case (lsb, f) =>
      if (f.getWidth > 0) f := flit(lsb + f.getWidth - 1, lsb)
      lsb + f.getWidth
    }
  }
}

class CHIREQ(params: CHIBundleParameters) extends CHIFlit(params) {
  val qos           = UInt(CHIWidths.qos.W)
  val tgtID         = UInt(params.nodeIDBits.W)
  val srcID         = UInt(params.nodeIDBits.W)
  val txnID         = UInt(CHIWidths.txnID.W)
  val returnNID     = UInt(params.nodeIDBits.W) // or StashNID
  val stashNIDValid = Bool()                    // or Endian
  val returnTxnID   = UInt(CHIWidths.txnID.W)   // or StashLPIDValid, StashLPID
  val opcode        = UInt(CHIWidths.reqOpcode.W)
  val size          = UInt(CHIWidths.size.W)
  val addr          = UInt(params.addrBits.W)
  val ns            = Bool()
  val likelyShared  = Bool()
  val allowRetry    = Bool()
  val order         = UInt(CHIWidths.order.W)
  val pCrdType      = UInt(CHIWidths.pCrdType.W)
  val memAttr       = UInt(CHIWidths.memAttr.W)
  val snpAttr       = Bool()
  val lpID          = UInt(CHIWidths.lpID.W)
  val excl          = Bool()                    // or SnoopMe
  val expCompAck    = Bool()
  val traceTag      = Bool()
  val rsvdc         = UInt(params.reqRSVDCBits.W)

  def fields = Seq(qos, tgtID, srcID, txnID, returnNID, stashNIDValid, returnTxnID, opcode, size, addr, ns, likelyShared,
    allowRetry, order, pCrdType, memAttr, snpAttr, lpID, excl, expCompAck, traceTag, rsvdc)
}

class CHIRSP(params: CHIBundleParameters) extends CHIFlit(params) {
  val qos      = UInt(CHIWidths.qos.W)
  val tgtID    = UInt(params.nodeIDBits.W)
  val srcID    = UInt(params.nodeIDBits.W)
  val txnID    = UInt(CHIWidths.txnID.W)
  val opcode   = UInt(CHIWidths.rspOpcode.W)
  val respErr  = UInt(CHIWidths.respErr.W)
  val resp     = UInt(CHIWidths.resp.W)
  val fwdState = UInt(CHIWidths.fwdState.W) // or DataPull
  val dbID     = UInt(CHIWidths.dbID.W)
  val pCrdType = UInt(CHIWidths.pCrdType.W)
  val traceTag = Bool()

  def fields = Seq(qos, tgtID, srcID, txnID, opcode, respErr, resp, fwdState, dbID, pCrdType, traceTag)
}

class CHISNP(params: CHIBundleParameters) extends CHIFlit(params) {
  val qos         = UInt(CHIWidths.qos.W)
  val srcID       = UInt(params.nodeIDBits.W)
  val txnID       = UInt(CHIWidths.txnID.W)
  val fwdNID      = UInt(params.nodeIDBits.W)
  val fwdTxnID    = UInt(CHIWidths.txnID.W) // or StashLPIDValid, StashLPID, or VMIDExt
  val opcode      = UInt(CHIWidths.snpOpcode.W)
  val addr        = UInt((params.addrBits - 3).W) // Addr[.., 3]
  val ns          = Bool()
  val doNotGoToSD = Bool()                        // or DoNotDataPull
  val retToSrc    = Bool()
  val traceTag    = Bool()

  def fields = Seq(qos, srcID, txnID, fwdNID, fwdTxnID, opcode, addr, ns, doNotGoToSD, retToSrc, traceTag)

  def byteAddr: UInt = addr << 3
}

/** DataCheck and Poison, which are optional, are left out. */
class CHIDAT(params: CHIBundleParameters) extends CHIFlit(params) {
  val qos        = UInt(CHIWidths.qos.W)
  val tgtID      = UInt(params.nodeIDBits.W)
  val srcID      = UInt(params.nodeIDBits.W)
  val txnID      = UInt(CHIWidths.txnID.W)
  val homeNID    = UInt(params.nodeIDBits.W)
  val opcode     = UInt(CHIWidths.datOpcode.W)
  val respErr    = UInt(CHIWidths.respErr.W)
  val resp       = UInt(CHIWidths.resp.W)
  val dataSource = UInt(CHIWidths.dataSource.W) // or FwdState, or DataPull
  val dbID       = UInt(CHIWidths.dbID.W)
  val ccID       = UInt(CHIWidths.ccID.W)
  val dataID     = UInt(CHIWidths.dataID.W)
  val traceTag   = Bool()
  val rsvdc      = UInt(params.datRSVDCBits.W)
  val be         = UInt((params.dataBits / 8).W)
  val data       = UInt(params.dataBits.W)

  def fields = Seq(qos, tgtID, srcID, txnID, homeNID, opcode, respErr, resp, dataSource, dbID, ccID, dataID, traceTag, rsvdc,
    be, data)
}

/** One CHI channel, seen from the transmitter */
class CHIChannel[+T <: CHIFlit](gen: T) extends Bundle {
  val flitpend = Output(Bool())
  val flitv    = Output(Bool())
  val flit     = Output(UInt(gen.getWidth.W))
  val lcrdv    = Input(Bool())
}

/** The CHI interface of a fully coherent Request Node (RN-F), seen from the RN-F */
class CHIRNFPort(val params: CHIBundleParameters) extends Bundle {
  val txreq = new CHIChannel(new CHIREQ(params))
  val txrsp = new CHIChannel(new CHIRSP(params))
  val txdat = new CHIChannel(new CHIDAT(params))
  val rxsnp = Flipped(new CHIChannel(new CHISNP(params)))
  val rxrsp = Flipped(new CHIChannel(new CHIRSP(params)))
  val rxdat = Flipped(new CHIChannel(new CHIDAT(params)))

  val txlinkactivereq = Output(Bool())
  val txlinkactiveack = Input(Bool())
  val rxlinkactivereq = Input(Bool())
  val rxlinkactiveack = Output(Bool())
  val txsactive       = Output(Bool())
  val rxsactive       = Input(Bool())
  val syscoreq        = Output(Bool())
  val syscoack        = Input(Bool())
}

/** The same six channels with ready-valid flow control, between an RN-F and its link layer */
class CHIRNFDecoupled(val params: CHIBundleParameters) extends Bundle {
  val txreq = Decoupled(new CHIREQ(params))
  val txrsp = Decoupled(new CHIRSP(params))
  val txdat = Decoupled(new CHIDAT(params))
  val rxsnp = Flipped(Decoupled(new CHISNP(params)))
  val rxrsp = Flipped(Decoupled(new CHIRSP(params)))
  val rxdat = Flipped(Decoupled(new CHIDAT(params)))
}
