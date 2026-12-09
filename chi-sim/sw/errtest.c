/* CHI errors through the uncached RN-F, with the Home Node model's error regions (sim -o errors=1):
 *   0x8d00_0000: reads get NDERR (the line is not given)
 *   0x8d10_0000: reads get DERR (the data is bad) until the line is written with good data
 * The DMA engine reads and writes them through the front-end port and counts the AXI4 error responses.
 */
#include "lib.h"

#define NDERR 0x8d000000ul
#define DERR  0x8d100000ul
#define BUF   0x8a000000ul
#define BUF2  0x8a100000ul
#define DMA   ((volatile uint64_t *)0x60200000ul)

static int failed;

/* Copy with the DMA engine; returns the number of AXI4 error responses */
static uint64_t dma(uint64_t src, uint64_t dst, uint64_t len) {
  uint64_t e = DMA[5];
  DMA[0] = src;
  DMA[1] = dst;
  DMA[2] = len;
  DMA[3] = 1;
  while (DMA[4]) ;
  return DMA[5] - e;
}

static void check(const char *what, uint64_t errors, int want) {
  int ok = want ? errors != 0 : errors == 0;
  printf("  %-44s %s (%lu error responses)\n", what, ok ? "ok" : "FAILED", errors);
  failed |= !ok;
}

int main(int h) {
  if (h) for (;;) asm volatile ("wfi");
  volatile uint64_t *buf = (volatile uint64_t *)BUF, *buf2 = (volatile uint64_t *)BUF2;
  for (int i = 0; i < 8; i++) buf[i] = 0x1111111111111111ull * (i + 1);
  asm volatile ("fence rw, rw" ::: "memory");
  printf("errtest\n");
  check("good line: read and write", dma(BUF, BUF2, 64), 0);
  check("NDERR: read", dma(NDERR, BUF2 + 64, 64), 1);
  check("NDERR: write (the line is not written back)", dma(BUF, NDERR + 64, 64), 1);
  check("DERR: read", dma(DERR, BUF2 + 128, 64), 1);
  check("DERR: write 8 of 64 bytes", dma(BUF, DERR + 0x48, 8), 0);
  check("  then the rest of the line is still bad", dma(DERR + 0x40, BUF2 + 192, 64), 1);
  check("DERR: write the whole line", dma(BUF, DERR + 0x80, 64), 0);
  check("  then it is good", dma(DERR + 0x80, BUF2 + 256, 64), 0);
  for (int i = 0; i < 8; i++)
    if (buf2[32 + i] != buf[i]) { printf("  data of the rewritten line: word %d is %lx\n", i, buf2[32 + i]); failed = 1; }
  DMA[6] = DMA[5];  /* the errors above are expected */
  printf("errtest %s\n", failed ? "FAILED" : "PASSED");
  return failed;
}
