// See LICENSE.SiFive for license details.

package freechips.rocketchip.subsystem

import chisel3._

import org.chipsalliance.cde.config._
import org.chipsalliance.diplomacy.ValName
import org.chipsalliance.diplomacy.bundlebridge._
import org.chipsalliance.diplomacy.lazymodule._
import org.chipsalliance.diplomacy.nodes._

import freechips.rocketchip.amba.chi.{CHIPortParams, CHIRNFPort, TLToCHI}
import freechips.rocketchip.diplomacy.AddressSet
import freechips.rocketchip.tilelink.{CHIDirtyGrantRequired, TLBusWrapperConnection, TLBusWrapperTopology, TLTempNode}
import freechips.rocketchip.util.Location

/** If set, memory is reached through CHI RN-F ports instead of a coherence manager in the subsystem. */
case object CHIKey extends Field[Option[CHIPortParams]](None)

/** Where the coherence manager leaves the CHI ports for [[CanHaveCHIPorts]] */
case object CHIPortLocation extends Location[BundleBridgeSource[Vec[CHIRNFPort]]]("chi")

object CHICoherenceManager {
  /** For [[BankedCoherenceParams]]. There is nothing on its memory side: the Home Node is outside of the subsystem. */
  val instantiate: CoherenceManagerWrapper.CoherenceManagerInstantiationFn = { context =>
    implicit val p: Parameters = context.p
    val params = p(CHIKey).getOrElse(throw new Exception("CHICoherenceManager needs CHIKey"))
    val tl2chi = LazyModule(new TLToCHI(params, p(NumTiles) max 1, context.locateTLBusWrapper(SBUS).beatBytes))
    context.anyLocationMap += (CHIPortLocation -> tl2chi.chiNode)
    (tl2chi.node, TLTempNode(), None)
  }
}

/** [[CoherentBusTopologyParams]] without the memory bus */
case class CHIBusTopologyParams(coherent: CoherentBusTopologyParams) extends TLBusWrapperTopology(
  instantiations = List((COH, CoherenceManagerWrapperParams(
    blockBytes = coherent.mbus.blockBytes,
    beatBytes = coherent.mbus.beatBytes,
    nBanks = 0,
    name = COH.name)(coherent.coherence.coherenceManager))),
  connections = List(
    (SBUS, COH, TLBusWrapperConnection(driveClockFromMaster = Some(true), nodeBinding = BIND_STAR)()))
)

/** Brings the CHI RN-F ports, if there are any, out of the subsystem. They use the clock of the system bus. */
trait CanHaveCHIPorts { this: BaseSubsystem =>
  private val chiSink = anyLocationMap.optional[BundleBridgeSource[Vec[CHIRNFPort]]](CHIPortLocation).map(_.makeSink())
  val chi = chiSink.map(sink => InModuleBody { sink.makeIO()(ValName("chi")) })
}

/** Replace the memory port by CHI RN-F ports, one per data cache and one for everything else.
  * The memory behind them has the address and size of the memory port.
  */
class WithCHI(rnNodeID: Int = 0, homeNodeID: Option[Int] = None) extends Config((site, here, up) => {
  case CHIKey => up(ExtMem).map { mem => CHIPortParams(
    address = AddressSet.misaligned(mem.master.base, mem.master.size),
    rnNodeID = rnNodeID,
    homeNodeID = homeNodeID) }
  case ExtMem => None
  case CHIDirtyGrantRequired => true
  case SubsystemBankedCoherenceKey => up(SubsystemBankedCoherenceKey).copy(coherenceManager = CHICoherenceManager.instantiate)
  case TLNetworkTopologyLocated(InSubsystem) => up(TLNetworkTopologyLocated(InSubsystem)).map {
    case c: CoherentBusTopologyParams => CHIBusTopologyParams(c)
    case other => other
  }
})
