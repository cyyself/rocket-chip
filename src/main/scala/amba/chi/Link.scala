// See LICENSE.SiFive for license details.

package freechips.rocketchip.amba.chi

import chisel3._
import chisel3.util._

/** Sends flits on a CHI channel; each flit uses up an L-Credit given by the receiver. */
class CHITransmitter[T <: CHIFlit](gen: T) extends Module {
  val io = IO(new Bundle {
    val run = Input(Bool()) // the link is in the RUN state
    val in  = Flipped(Decoupled(gen))
    val out = new CHIChannel(gen)
  })

  val maxCredits = 15 // a receiver gives at most 15 L-Credits
  val credits = RegInit(0.U(log2Ceil(maxCredits + 1).W))
  credits := credits + io.out.lcrdv - io.in.fire
  assert (!(io.out.lcrdv && !io.in.fire && credits === maxCredits.U), "CHI: more than 15 L-Credits")

  io.in.ready := io.run && credits =/= 0.U
  io.out.flitpend := true.B
  io.out.flitv := RegNext(io.in.fire, false.B)
  io.out.flit := RegEnable(io.in.bits.pack, io.in.fire)
}

/** Receives flits from a CHI channel into a queue, and gives an L-Credit for every free entry. */
class CHIReceiver[T <: CHIFlit](gen: T, entries: Int) extends Module {
  val io = IO(new Bundle {
    val run  = Input(Bool())
    val idle = Output(Bool()) // the transmitter has no L-Credits
    val in   = Flipped(new CHIChannel(gen))
    val out  = Decoupled(gen)
  })
  require (entries >= 1 && entries <= 15)

  val queue = Module(new Queue(gen, entries))
  val credits = RegInit(0.U(log2Ceil(entries + 1).W)) // L-Credits at the transmitter, or on their way to it
  val give = io.run && credits +& queue.io.count < entries.U
  credits := credits + give - io.in.flitv
  assert (!io.in.flitv || credits =/= 0.U, "CHI: flit received without an L-Credit")

  val flit = Wire(gen)
  flit.unpack(io.in.flit)
  io.in.lcrdv := RegNext(give, false.B)
  io.idle := credits === 0.U
  queue.io.enq.valid := io.in.flitv && flit.opcode =/= 0.U // opcode 0 only returns an L-Credit
  queue.io.enq.bits := flit
  io.out <> queue.io.deq
}

/** The link layer of an RN-F. Both links come up after reset; the RN-F never takes its transmit link down. */
class CHIRNFLink(params: CHIBundleParameters, entries: Int) extends Module {
  val io = IO(new Bundle {
    val rn   = Flipped(new CHIRNFDecoupled(params))
    val port = new CHIRNFPort(params)
  })
  val rn = io.rn
  val port = io.port
  val up = RegNext(true.B, false.B)

  // transmit link: activated by us
  port.txlinkactivereq := up
  val txRun = up && port.txlinkactiveack
  // receive link: activated by the interconnect. It is down again only when all L-Credits have come back.
  val rxIdle = Wire(Bool())
  val rxAck = RegNext(port.rxlinkactivereq || !rxIdle, false.B)
  port.rxlinkactiveack := rxAck
  val rxRun = port.rxlinkactivereq && rxAck

  // join the coherency domain before the first request
  port.txsactive := up
  port.syscoreq := up
  val coherent = up && port.syscoack

  def transmit[T <: CHIFlit](from: DecoupledIO[T], to: CHIChannel[T], enable: Bool): Unit = {
    val tx = Module(new CHITransmitter(chiselTypeOf(from.bits)))
    tx.io.run := txRun
    tx.io.in.valid := from.valid && enable
    tx.io.in.bits := from.bits
    from.ready := tx.io.in.ready && enable
    to <> tx.io.out
  }
  def receive[T <: CHIFlit](from: CHIChannel[T], to: DecoupledIO[T]): Bool = {
    val rx = Module(new CHIReceiver(chiselTypeOf(to.bits), entries))
    rx.io.run := rxRun
    rx.io.in <> from
    to <> rx.io.out
    rx.io.idle
  }

  transmit(rn.txreq, port.txreq, coherent)
  transmit(rn.txrsp, port.txrsp, true.B)
  transmit(rn.txdat, port.txdat, true.B)
  rxIdle := Seq(receive(port.rxsnp, rn.rxsnp), receive(port.rxrsp, rn.rxrsp), receive(port.rxdat, rn.rxdat)).reduce(_ && _)
}
