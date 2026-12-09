// Simulates CHIHarness with a Home Node (home_node.hpp) at its CHI ports.
//
// Usage: sim [-s seed] [-c max_cycles] [-f] [-o option=value]... image.bin
//   -f: the Home Node starts requests strictly in order of arrival; -o: see HomeNode::Options
//
// Devices at the AXI4 ports:
//   0x6000_0000  exit: write (code << 1 | 1)
//   0x6010_0000  console: write a character to +4; +8 is always 0 (ready)
//   0x6020_0000  DMA at the front-end port: +0 source, +8 destination, +16 length, +24 write 1 to start, +32 busy,
//                +40 AXI4 error responses so far, +48 the number of error responses that the program expects at the end
#include "VCHIHarness.h"
#include "verilated.h"
#include "home_node.hpp"
#include <chrono>

#ifndef NRN
#error "NRN: number of CHI ports"
#endif
static VCHIHarness *top;

#define CHANNEL(p) Channel{&top->p##_flitv, &top->p##_lcrdv, &top->p##_flit, sizeof(top->p##_flit), &top->p##_flitpend}
#define PORT(i) Port{CHANNEL(chi_##i##_txreq), CHANNEL(chi_##i##_txrsp), CHANNEL(chi_##i##_txdat),                    \
  CHANNEL(chi_##i##_rxsnp), CHANNEL(chi_##i##_rxrsp), CHANNEL(chi_##i##_rxdat), &top->chi_##i##_txlinkactivereq,      \
  &top->chi_##i##_txlinkactiveack, &top->chi_##i##_rxlinkactivereq, &top->chi_##i##_rxlinkactiveack,                  \
  &top->chi_##i##_rxsactive, &top->chi_##i##_syscoreq, &top->chi_##i##_syscoack}

// Copies memory through the front-end AXI4 port, with up to 8 bursts of one cache line in flight
struct DMA {
  uint64_t src = 0, dst = 0, len = 0, copies = 0;
  bool busy = false, reading = false;
  std::vector<uint8_t> buf;              // whole words around the source, then around the destination
  uint64_t first = 0, bytes = 0, next = 0;   // the words accessed, and the next burst
  std::map<int, uint64_t> inFlight;      // ID -> address
  int wLeft = 0;
  uint64_t wAddr = 0;
  bool arFire, awFire, wFire, rFire, bFire, rLast;
  int rID, bID, errors = 0, expected = 0;
  uint64_t rData;

  void start() {
    busy = reading = true;
    begin(src);
    buf.assign(bytes, 0);
  }
  void begin(uint64_t addr) {
    first = next = addr & ~7ull;
    bytes = ((addr + len + 7) & ~7ull) - first;
  }
  uint64_t burst(uint64_t a) { return std::min((a | 63) + 1, first + bytes) - a; }
  void sample() {
    arFire = top->l2_frontend_bus_axi4_0_ar_valid && top->l2_frontend_bus_axi4_0_ar_ready;
    awFire = top->l2_frontend_bus_axi4_0_aw_valid && top->l2_frontend_bus_axi4_0_aw_ready;
    wFire = top->l2_frontend_bus_axi4_0_w_valid && top->l2_frontend_bus_axi4_0_w_ready;
    rFire = top->l2_frontend_bus_axi4_0_r_valid && top->l2_frontend_bus_axi4_0_r_ready;
    bFire = top->l2_frontend_bus_axi4_0_b_valid && top->l2_frontend_bus_axi4_0_b_ready;
    rID = top->l2_frontend_bus_axi4_0_r_bits_id;
    rLast = top->l2_frontend_bus_axi4_0_r_bits_last;
    rData = top->l2_frontend_bus_axi4_0_r_bits_data;
    bID = top->l2_frontend_bus_axi4_0_b_bits_id;
    errors += (rFire && top->l2_frontend_bus_axi4_0_r_bits_resp) + (bFire && top->l2_frontend_bus_axi4_0_b_bits_resp);
  }
  int freeID() { for (int i = 0; i < 8; i++) if (!inFlight.count(i)) return i; return -1; }
  void drive() {
    top->l2_frontend_bus_axi4_0_r_ready = top->l2_frontend_bus_axi4_0_b_ready = 1;
    if (arFire) top->l2_frontend_bus_axi4_0_ar_valid = 0;
    if (awFire) top->l2_frontend_bus_axi4_0_aw_valid = 0;
    if (wFire) {
      top->l2_frontend_bus_axi4_0_w_valid = 0;
      wAddr += 8;
      wLeft--;
    }
    if (!busy) return;
    if (rFire) {
      uint64_t &a = inFlight[rID];
      memcpy(&buf[a - first], &rData, 8);
      a += 8;
      if (rLast) inFlight.erase(rID);
    }
    if (bFire) inFlight.erase(bID);
    bool last = next == first + bytes, idle = inFlight.empty() && !wLeft;
    if (reading && last && idle) {
      std::vector<uint8_t> d(buf.begin() + (src & 7), buf.begin() + (src & 7) + len);
      reading = false;
      begin(dst);
      buf.assign(bytes, 0);
      memcpy(&buf[dst & 7], d.data(), len);
    } else if (last && idle) {
      busy = false;
      copies++;
      return;
    } else if (!last && freeID() >= 0) {
      if (reading && !top->l2_frontend_bus_axi4_0_ar_valid) {
        top->l2_frontend_bus_axi4_0_ar_valid = 1;
        top->l2_frontend_bus_axi4_0_ar_bits_id = freeID();
        top->l2_frontend_bus_axi4_0_ar_bits_addr = next;
        top->l2_frontend_bus_axi4_0_ar_bits_len = burst(next) / 8 - 1;
        inFlight[freeID()] = next;
        next += burst(next);
      } else if (!reading && !top->l2_frontend_bus_axi4_0_aw_valid && !wLeft) {
        top->l2_frontend_bus_axi4_0_aw_valid = 1;
        top->l2_frontend_bus_axi4_0_aw_bits_id = freeID();
        top->l2_frontend_bus_axi4_0_aw_bits_addr = wAddr = next;
        top->l2_frontend_bus_axi4_0_aw_bits_len = burst(next) / 8 - 1;
        wLeft = burst(next) / 8;
        inFlight[freeID()] = next;
        next += burst(next);
      }
    }
    if (wLeft && !top->l2_frontend_bus_axi4_0_w_valid) {
      uint64_t d;
      uint8_t strb = 0;
      memcpy(&d, &buf[wAddr - first], 8);
      for (int i = 0; i < 8; i++) strb |= (wAddr + i >= dst && wAddr + i < dst + len) << i;
      top->l2_frontend_bus_axi4_0_w_valid = 1;
      top->l2_frontend_bus_axi4_0_w_bits_data = d;
      top->l2_frontend_bus_axi4_0_w_bits_strb = strb;
      top->l2_frontend_bus_axi4_0_w_bits_last = wLeft == 1;
    }
  }
};

// The devices at the MMIO port: one read and one write at a time
struct MMIO {
  DMA &dma;
  bool exited = false;
  int code = 0;
  bool arFire, awFire, wFire, rFire, bFire, gotAW = false, gotW = false;
  uint64_t arAddr, awAddr, wData;
  int arID, awID;

  uint64_t read(uint64_t a) {
    switch (a & ~7ull) {
      case 0x60200000: return dma.src;
      case 0x60200008: return dma.dst;
      case 0x60200010: return dma.len;
      case 0x60200020: return dma.busy;
      case 0x60200028: return dma.errors;
    }
    return 0;
  }
  void write(uint64_t a, uint64_t d) {
    switch (a) {
      case 0x60000000: if (d & 1) { exited = true; code = d >> 1; } break;
      case 0x60100004: putchar(d >> 32 & 0xff); fflush(stdout); break;
      case 0x60200000: dma.src = d; break;
      case 0x60200008: dma.dst = d; break;
      case 0x60200010: dma.len = d; break;
      case 0x60200018: if ((d & 1) && dma.len && !dma.busy) dma.start(); break;
      case 0x60200030: dma.expected = d; break;
      default: fprintf(stderr, "[sim] write to %lx\n", a);
    }
  }
  void sample() {
    arFire = top->mmio_axi4_0_ar_valid && top->mmio_axi4_0_ar_ready;
    awFire = top->mmio_axi4_0_aw_valid && top->mmio_axi4_0_aw_ready;
    wFire = top->mmio_axi4_0_w_valid && top->mmio_axi4_0_w_ready;
    rFire = top->mmio_axi4_0_r_valid && top->mmio_axi4_0_r_ready;
    bFire = top->mmio_axi4_0_b_valid && top->mmio_axi4_0_b_ready;
    if (arFire) { arAddr = top->mmio_axi4_0_ar_bits_addr; arID = top->mmio_axi4_0_ar_bits_id; }
    if (awFire) { awAddr = top->mmio_axi4_0_aw_bits_addr; awID = top->mmio_axi4_0_aw_bits_id; gotAW = true; }
    if (wFire) { wData = top->mmio_axi4_0_w_bits_data; gotW = true; }
    if ((arFire && top->mmio_axi4_0_ar_bits_len) || (awFire && top->mmio_axi4_0_aw_bits_len)) {
      fprintf(stderr, "[sim] MMIO burst\n");
      exit(4);
    }
  }
  void drive() {
    if (rFire) top->mmio_axi4_0_r_valid = 0;
    if (bFire) top->mmio_axi4_0_b_valid = 0;
    if (arFire) {
      top->mmio_axi4_0_r_valid = 1;
      top->mmio_axi4_0_r_bits_id = arID;
      top->mmio_axi4_0_r_bits_data = read(arAddr);
      top->mmio_axi4_0_r_bits_last = 1;
    }
    if (gotAW && gotW) {
      gotAW = gotW = false;
      write(awAddr, wData);
      top->mmio_axi4_0_b_valid = 1;
      top->mmio_axi4_0_b_bits_id = awID;
    }
    top->mmio_axi4_0_ar_ready = !top->mmio_axi4_0_r_valid;
    top->mmio_axi4_0_aw_ready = !gotAW && !top->mmio_axi4_0_b_valid;
    top->mmio_axi4_0_w_ready = !gotW && !top->mmio_axi4_0_b_valid;
  }
};

int main(int argc, char **argv) {
  HomeNode::Options o;
  uint64_t maxCycles = 0;
  const char *image = nullptr;
  std::vector<const char *> vargs{argv[0]};
  for (int i = 1; i < argc; i++) {
    std::string a = argv[i];
    if (a == "-s" && i + 1 < argc) o.seed = atoi(argv[++i]);
    else if (a == "-c" && i + 1 < argc) maxCycles = strtoull(argv[++i], nullptr, 0);
    else if (a == "-f") o.fifo = true;
    else if (a == "-o" && i + 1 < argc) {
      std::string s = argv[++i];
      size_t eq = s.find('=');
      std::map<std::string, int *> names{{"retry", &o.retry}, {"snoop", &o.snoop}, {"broadcast", &o.broadcast},
                                         {"send", &o.send}, {"latency", &o.latency}, {"errors", &o.errors}};
      if (eq == std::string::npos || !names.count(s.substr(0, eq))) { fprintf(stderr, "bad option %s\n", s.c_str()); return 4; }
      *names[s.substr(0, eq)] = atoi(s.c_str() + eq + 1);
    } else if (a[0] == '+') vargs.push_back(argv[i]);
    else image = argv[i];
  }
  if (!image) { fprintf(stderr, "usage: %s [-s seed] [-c max_cycles] [-f] [-o option=value]... image.bin\n", argv[0]); return 4; }
  Verilated::commandArgs((int)vargs.size(), vargs.data());
  Verilated::fatalOnError(false);   // a failed assertion ends the run below (aborting may hang with --threads)
  top = new VCHIHarness;

  HomeNode home({PORT(0), PORT(1),
#if NRN > 2
                 PORT(2),
#endif
#if NRN > 3
                 PORT(3), PORT(4),
#endif
                }, 0x80000000, 0x10000000, o);
  FILE *f = fopen(image, "rb");
  if (!f || !fread(home.mem.data(), 1, home.mem.size(), f)) { perror(image); return 4; }
  fclose(f);

  DMA dma;
  MMIO mmio{dma};
  top->l2_frontend_bus_axi4_0_ar_bits_size = top->l2_frontend_bus_axi4_0_aw_bits_size = 3;
  top->l2_frontend_bus_axi4_0_ar_bits_burst = top->l2_frontend_bus_axi4_0_aw_bits_burst = 1;

  auto t0 = std::chrono::steady_clock::now();
  uint64_t cycle = 0;
  int ret = 0;
  top->reset = 1;
  for (; !Verilated::gotFinish() && !Verilated::gotError() && !mmio.exited; cycle++) {
    if (maxCycles && cycle >= maxCycles) { fprintf(stderr, "[sim] cycle limit\n"); ret = 124; break; }
    if (cycle == 20) top->reset = 0;
    bool run = cycle > 20;
    if (run) { home.sample(); dma.sample(); mmio.sample(); }
    top->clock = 1;
    top->eval();
    if (run) { home.drive(); dma.drive(); mmio.drive(); }
    top->clock = 0;
    top->eval();
  }
  if (mmio.exited) ret = mmio.code;
  else if (Verilated::gotFinish() || Verilated::gotError()) { fprintf(stderr, "[sim] $finish or assertion\n"); ret = 2; }
  home.report(stderr);
  if (dma.errors != dma.expected) fprintf(stderr, "[sim] %d AXI4 error responses, %d expected\n", dma.errors, dma.expected);
  if (!ret && (home.errors || dma.errors != dma.expected)) ret = 3;
  double s = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
  fprintf(stderr, "[sim] seed %u: exit code %d after %lu cycles (%.0f kHz), %lu DMA copies\n", o.seed, ret, cycle, cycle / s / 1e3,
          dma.copies);
  top->final();
  return ret;
}
