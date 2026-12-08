// See LICENSE.SiFive for license details.

package freechips.rocketchip.amba.chi

/** Sizes of the CHI Issue B flits.
  *
  * Only what Issue B leaves to the implementation is a parameter; the fixed widths are in [[CHIWidths]].
  */
case class CHIBundleParameters(
  nodeIDBits:   Int = 7,
  addrBits:     Int = 48,
  dataBits:     Int = 256,
  reqRSVDCBits: Int = 4,
  datRSVDCBits: Int = 4)
{
  require (nodeIDBits >= 7 && nodeIDBits <= 11, s"CHI-B NodeID is 7 to 11 bits, not $nodeIDBits")
  require (addrBits >= 44 && addrBits <= 52, s"CHI-B addresses are 44 to 52 bits, not $addrBits")
  require (Seq(128, 256, 512).contains(dataBits), s"CHI-B data is 128, 256 or 512 bits, not $dataBits")
  for (w <- Seq(reqRSVDCBits, datRSVDCBits))
    require (Seq(0, 4, 12, 16, 24, 32).contains(w), s"CHI-B RSVDC cannot be $w bits")
}

/** Field widths fixed by Issue B. Several of them grew in later issues: TxnID and DBID are 12 bits in Issue E,
  * and the opcodes are 7 (REQ), 5 (RSP) and 4 bits (DAT).
  */
object CHIWidths {
  val qos        = 4
  val txnID      = 8
  val dbID       = 8
  val reqOpcode  = 6
  val rspOpcode  = 4
  val snpOpcode  = 5
  val datOpcode  = 3
  val size       = 3
  val order      = 2
  val pCrdType   = 4
  val memAttr    = 4
  val lpID       = 5
  val respErr    = 2
  val resp       = 3
  val fwdState   = 3
  val dataSource = 3
  val ccID       = 2
  val dataID     = 2
}
