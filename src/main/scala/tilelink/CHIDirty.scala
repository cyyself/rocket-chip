// See LICENSE.SiFive for license details.

package freechips.rocketchip.tilelink

import chisel3._
import org.chipsalliance.cde.config.Field
import freechips.rocketchip.util.{BundleField, ControlKey}

/** D-channel response field set by a TileLink-to-CHI bridge on Grant/GrantData.
  *
  * TileLink cannot express that a Grant passes ownership of *dirty* data (CHI
  * CompData with Resp = UD_PD): a client that receives toT believes its copy is
  * clean and may later drop it with a dataless Release. When this bit is set,
  * the receiving cache must install the block in its Dirty state so the data is
  * eventually written back.
  */
case object CHIDirtyKey extends ControlKey[Bool]("chi_dirty")
case class CHIDirtyField() extends BundleField[Bool](CHIDirtyKey, Output(Bool()), _ := false.B)

/** When true, caches that support probes must see [[CHIDirtyKey]] on their D
  * channel (elaboration fails otherwise), so the field cannot be silently
  * dropped by an adapter between the bridge and the cache.
  */
case object CHIDirtyGrantRequired extends Field[Boolean](false)
