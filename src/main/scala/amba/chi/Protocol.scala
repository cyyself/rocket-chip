// See LICENSE.SiFive for license details.

package freechips.rocketchip.amba.chi

import chisel3._

// The opcode encodings of CHI Issue B, one object per channel.

object CHIREQOpcode {
  private def op(x: Int) = x.U(CHIWidths.reqOpcode.W)
  def ReqLCrdReturn        = op(0x00)
  def ReadShared           = op(0x01)
  def ReadClean            = op(0x02)
  def ReadOnce             = op(0x03)
  def ReadNoSnp            = op(0x04)
  def PCrdReturn           = op(0x05)
  def ReadUnique           = op(0x07)
  def CleanShared          = op(0x08)
  def CleanInvalid         = op(0x09)
  def MakeInvalid          = op(0x0A)
  def CleanUnique          = op(0x0B)
  def MakeUnique           = op(0x0C)
  def Evict                = op(0x0D)
  def DVMOp                = op(0x14)
  def WriteEvictFull       = op(0x15)
  def WriteCleanFull       = op(0x17)
  def WriteUniquePtl       = op(0x18)
  def WriteUniqueFull      = op(0x19)
  def WriteBackPtl         = op(0x1A)
  def WriteBackFull        = op(0x1B)
  def WriteNoSnpPtl        = op(0x1C)
  def WriteNoSnpFull       = op(0x1D)
  def WriteUniqueFullStash = op(0x20)
  def WriteUniquePtlStash  = op(0x21)
  def StashOnceShared      = op(0x22)
  def StashOnceUnique      = op(0x23)
  def ReadOnceCleanInvalid = op(0x24)
  def ReadOnceMakeInvalid  = op(0x25)
  def ReadNotSharedDirty   = op(0x26)
  def CleanSharedPersist   = op(0x27)
  def PrefetchTgt          = op(0x3A)
}

object CHIRSPOpcode {
  private def op(x: Int) = x.U(CHIWidths.rspOpcode.W)
  def RespLCrdReturn = op(0x0)
  def SnpResp        = op(0x1)
  def CompAck        = op(0x2)
  def RetryAck       = op(0x3)
  def Comp           = op(0x4)
  def CompDBIDResp   = op(0x5)
  def DBIDResp       = op(0x6)
  def PCrdGrant      = op(0x7)
  def ReadReceipt    = op(0x8)
  def SnpRespFwded   = op(0x9)
}

object CHISNPOpcode {
  private def op(x: Int) = x.U(CHIWidths.snpOpcode.W)
  def SnpLCrdReturn        = op(0x00)
  def SnpShared            = op(0x01)
  def SnpClean             = op(0x02)
  def SnpOnce              = op(0x03)
  def SnpNotSharedDirty    = op(0x04)
  def SnpUniqueStash       = op(0x05)
  def SnpMakeInvalidStash  = op(0x06)
  def SnpUnique            = op(0x07)
  def SnpCleanShared       = op(0x08)
  def SnpCleanInvalid      = op(0x09)
  def SnpMakeInvalid       = op(0x0A)
  def SnpStashUnique       = op(0x0B)
  def SnpStashShared       = op(0x0C)
  def SnpDVMOp             = op(0x0D)
  def SnpSharedFwd         = op(0x11)
  def SnpCleanFwd          = op(0x12)
  def SnpOnceFwd           = op(0x13)
  def SnpNotSharedDirtyFwd = op(0x14)
  def SnpUniqueFwd         = op(0x17)
}

object CHIDATOpcode {
  private def op(x: Int) = x.U(CHIWidths.datOpcode.W)
  def DataLCrdReturn    = op(0x0)
  def SnpRespData       = op(0x1)
  def CopyBackWrData    = op(0x2)
  def NonCopyBackWrData = op(0x3)
  def CompData          = op(0x4)
  def SnpRespDataPtl    = op(0x5)
  def SnpRespDataFwded  = op(0x6)
  def WriteDataCancel   = op(0x7)
}

/** The Resp field: a cache state in the low two bits, PassDirty in the third. */
object CHIResp {
  private def r(x: Int) = x.U(CHIWidths.resp.W)
  def I         = r(0)
  def SC        = r(1)
  def UC        = r(2) // also UD in a snoop response
  def SD        = r(3)
  def PassDirty = r(4)
  def I_PD      = r(4)
  def UD_PD     = r(6)

  def state(resp: UInt): UInt = resp(1, 0)
  def passDirty(resp: UInt): Bool = resp(2)
}

object CHIRespErr {
  def OK    = 0.U(CHIWidths.respErr.W)
  def EXOK  = 1.U(CHIWidths.respErr.W)
  def DERR  = 2.U(CHIWidths.respErr.W)
  def NDERR = 3.U(CHIWidths.respErr.W)
}

/** The bits of the MemAttr field */
object CHIMemAttr {
  def EWA       = 1.U(CHIWidths.memAttr.W)
  def Device    = 2.U(CHIWidths.memAttr.W)
  def Cacheable = 4.U(CHIWidths.memAttr.W)
  def Allocate  = 8.U(CHIWidths.memAttr.W)
}
