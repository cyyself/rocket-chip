// See LICENSE.SiFive for license details.

package freechips.rocketchip.system

import chisel3._

import org.chipsalliance.cde.config._
import org.chipsalliance.diplomacy.lazymodule._

import freechips.rocketchip.devices.debug.{Debug, DebugModuleKey}
import freechips.rocketchip.devices.tilelink.BootROMLocated
import freechips.rocketchip.rocket.WithNBigCores
import freechips.rocketchip.subsystem._

/** The top of the CHI simulation in chi-sim: ExampleRocketSystem with its CHI and AXI4 ports, one clock and no debugger */
class CHIHarness()(implicit p: Parameters) extends Module {
  val ldut = LazyModule(new ExampleRocketSystem)
  val dut = Module(ldut.module)

  ldut.io_clocks.get.elements.values.foreach { c =>
    c.clock := clock
    c.reset := reset
  }
  dut.tieOffInterrupts()

  Debug.tieoffDebug(ldut.debug, ldut.resetctrl, Some(ldut.psd))

  private def bringOut[T <: Data](port: T): T = {
    val io = IO(chiselTypeOf(port))
    io <> port
    io
  }
  val chi = bringOut(ldut.chi.getOrElse(throw new Exception("CHIHarness needs a configuration with CHI")).getWrappedValue)
  val mmio_axi4 = bringOut(ldut.mmio_axi4.getWrappedValue)
  val l2_frontend_bus_axi4 = bringOut(ldut.l2_frontend_bus_axi4.getWrappedValue)
}

/** No debug module; the boot ROM jumps to memory at reset. */
class WithBootFromMemory extends Config((site, here, up) => {
  case DebugModuleKey => None
  case BootROMLocated(x) => up(BootROMLocated(x)).map(_.copy(hang = 0x10000))
})

class CHIConfig(n: Int) extends Config(
  new WithCHI ++
  new WithBootFromMemory ++
  new WithNBigCores(n) ++
  new WithCoherentBusTopology ++
  new BaseConfig)

class CHISingleCoreConfig extends CHIConfig(1)
class CHIDualCoreConfig extends CHIConfig(2)
class CHIQuadCoreConfig extends CHIConfig(4)
