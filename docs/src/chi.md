# CHI Issue B ports

With `WithCHI`, the subsystem has CHI Issue B (`RN-F`) ports in place of its AXI4 memory port. The Home Node, with the L2 or
L3 cache if there is one, is outside of rocket-chip:

```
   tile 0         tile 1        ...    I$, DMA
   D$ (TL-C)      D$ (TL-C)            (TL-UH)
      |              |                   |
   ---+--------------+-------------------+--------- sbus ---+--- cbus, MMIO (AXI4), ...
                           |                        
                        TLToCHI     the subsystem's coherence manager (COH)
                   |       |        |
                 RN-F 0  RN-F 1   RN-F 2      io: chi(0), chi(1), chi(2)
                   |       |        |
                  (CHI interconnect and Home Node: not part of rocket-chip)
```

Each D$ has an RN-F of its own. The last RN-F is for the clients that hold no copies: instruction caches, the front-end bus
(DMA) and the debug module. MMIO does not use CHI.

| File | |
| --- | --- |
| `amba/chi/Parameters.scala`, `Protocol.scala`, `Bundles.scala` | Issue B flits, opcodes and encodings |
| `amba/chi/Link.scala` | link layer: L-Credits, link activation, `SYSCOREQ` |
| `amba/chi/TLToCHI.scala` | TileLink-C to RN-F |
| `tilelink/CHIDirty.scala`, `rocket/DCache.scala` | dirty Grants (see below) |
| `subsystem/CHI.scala` | `CHIKey`, `WithCHI`, `CanHaveCHIPorts` |
| `system/CHIHarness.scala` | example configurations and the top of the simulation |
| `chi-sim` | simulation in Verilator, with a Home Node in C++ |

## How to use it

```scala
class MyConfig extends Config(new WithCHI ++ new WithNBigCores(2) ++ new WithCoherentBusTopology ++ new BaseConfig)
```

and mix `CanHaveCHIPorts` into the system, as `ExampleRocketSystem` does. `system.chi` is then the `Vec` of ports (an
`Option`: without `WithCHI` there are none and nothing changes). Memory has the address range of `ExtMem`. The ports are in the
clock domain of the system bus.

By default the RN-Fs have the node IDs 0, 1, ... and send all requests to the Home Node with the next ID. The parameters of
`WithCHI` change that. `CHIPortParams` has the flit widths and the number of outstanding transactions. With the default widths
(7-bit NodeID, 48-bit address, 256-bit data, 4-bit RSVDC, no DataCheck or Poison) the flits are: REQ 125 bits, RSP 51, SNP 88,
DAT 349.

To elaborate:

```sh
mill -i 'emulator[freechips.rocketchip.system.CHIHarness,freechips.rocketchip.system.CHIDualCoreConfig].generator.elaborate'
```

To simulate, with 1, 2 or 4 cores:

```sh
cd chi-sim && make CORES=2 run
```

This needs mill, a JDK, firtool, Verilator and a RISC-V gcc, but no spike. The Home Node in `home_node.hpp` makes random use
of the freedom that CHI allows, such as RetryAck and the choice of snoops, and checks what the RN-Fs send. A run that breaks a
rule ends with a non-zero exit code. `build/2/sim -s <seed> <image>` runs any bare-metal image that starts at 0x8000_0000.
`make CORES=2 errtest` checks how NDERR and DERR are handled, with DMA through the last RN-F.

## Mapping

| TileLink | CHI request | |
| --- | --- | --- |
| Acquire NtoB | ReadNotSharedDirty | Grant toB for SC, toT for UC and UD_PD; CompAck after GrantAck |
| Acquire NtoT, BtoT | ReadUnique | Grant toT |
| Release | Evict | |
| ReleaseData | WriteBackFull, CopyBackWrData | |
| Get | ReadNotSharedDirty, then Evict (or WriteBackFull if UD_PD) | last RN-F |
| Put | ReadUnique, then WriteBackFull | last RN-F; the data is merged into the line |

| Snoop | Probe |
| --- | --- |
| SnpShared, SnpClean, SnpNotSharedDirty, SnpOnce | toB |
| SnpUnique, SnpCleanInvalid, SnpMakeInvalid, SnpUniqueStash, SnpMakeInvalidStash | toN |
| SnpCleanShared | toT |
| any of them with RetToSrc = 1 | toN |

A ProbeAck becomes SnpResp, and a ProbeAckData SnpRespData with `_PD`. A snoop to a line that the D$ has just released, or to
one that the last RN-F has for the moment, is answered without a Probe. So is a snoop with NS = 1 or of an address outside of
memory: such lines are never requested, and the answer is SnpResp_I.

RetToSrc asks for the data of every copy that the snoopee keeps. A D$ sends no data in the ProbeAck of a clean line, so with
RetToSrc the D$ gives up its copy: SnpResp_I, or SnpRespData_I_PD if the line was dirty.

| Error | |
| --- | --- |
| CompData with NDERR | The line is not given: Grant with `denied` (the D$ does not keep the line, and retries the access), AccessAck(Data) with `denied`. Nothing is written back. |
| CompData with DERR | Grant or AccessAckData with `corrupt`. A Put that does not overwrite the whole line writes it back with DERR. |
| `corrupt` in ReleaseData or ProbeAckData | CopyBackWrData or SnpRespData with DERR |

The state machines are explained where they are, in `TLToCHI.scala`. Two points affect other code:

* **Dirty Grants.** A Home Node may answer a read with UD_PD: the requester gets the line *and* has to write it back.
  TileLink has no such Grant. The bridge marks it with the D channel's user bit `chi_dirty`, and the D$ installs the line as
  Dirty instead of Trunk. Without CHI the bit does not exist.
* **No deadlock through write-backs.** Rocket's D$ takes no Probe while it has a Release to send, and CHI does not let a snoop
  wait for a WriteBackFull. So the bridge accepts an Acquire only when it also has room for the Release of that miss. A cache
  flush releases lines without Acquires; then the ReleaseAck of a Release that takes the last free entry waits until an entry
  is free, and in the meantime the D$ takes no Probe of a line in the same set. So the Home Node has to complete WriteBackFull
  and Evict without waiting for a snoop of another line.

## Limitations

* A single Home Node. Atomics and exclusives stay in the D$: no CHI atomic or exclusive transactions are sent.
* No direct cache transfer: forwarding snoops (`Snp*Fwd`), SnpStashShared, SnpStashUnique and SnpDVMOp trip an assertion. The
  Home Node must not send them.
* A D$ does not return clean data, even if RetToSrc is set: TileLink's ProbeAck has no data then.
* Get and Put take a whole line and two CHI requests. ReadOnce and WriteUnique would be cheaper.
* 8-byte system bus, 64-byte lines, 256-bit CHI data; no DataCheck, Poison or MPAM.
* Only the blocking D$ (`nMSHRs = 0`), without tag ECC. Every TileLink client that takes Probes gets an RN-F and has to
  honour `chi_dirty`; Rocket's blocking D$ is the only one that does.
* The RN-F never takes its transmit link down, and never leaves the coherency domain.
