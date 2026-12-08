/* Multi-hart cache coherence stress test for Rocket.
 *
 * Every test checks its own result; the first failure prints details and the
 * program exits with a non-zero code. Sizes scale with SCALE (default 1).
 */
#include "lib.h"

#ifndef NHARTS
#define NHARTS 1
#endif
#ifndef SCALE
#define SCALE 1
#endif
#ifndef TESTS
#define TESTS 0x1ff  /* bit mask over tests[] in main() */
#endif

#define LINE 64
static volatile int fails;

#define CHECK(cond, ...) do { if (!(cond)) { printf("FAIL h%d %s:%d: ", hartid(), __func__, __LINE__); \
  printf(__VA_ARGS__); printf("\n"); __atomic_add_fetch(&fails, 1, __ATOMIC_RELAXED); } } while (0)

static inline uint64_t mix(uint64_t x) {
  x ^= x >> 33; x *= 0xff51afd7ed558ccdull; x ^= x >> 33; x *= 0xc4ceb9fe1a85ec53ull; x ^= x >> 33;
  return x;
}

/* ---------------- shared data ---------------- */
static volatile uint32_t amo_counter __attribute__((aligned(LINE)));
static volatile uint64_t lrsc_counter __attribute__((aligned(LINE)));
static volatile int big_lock __attribute__((aligned(LINE)));
static volatile uint64_t locked_data[32] __attribute__((aligned(LINE)));   /* 4 lines, updated under the lock */
static volatile uint64_t false_share[8] __attribute__((aligned(LINE)));   /* one line, one word per hart */
static volatile uint64_t mailbox[NHARTS][64] __attribute__((aligned(LINE))); /* 8 lines per hart */
static volatile uint64_t mailbox_seq[NHARTS][8] __attribute__((aligned(LINE)));

#ifndef SWEEP_KB
#define SWEEP_KB 768                                     /* per hart: larger than the LLC */
#endif
#define SWEEP_BYTES (SWEEP_KB * 1024ul)
#define SWEEP_BASE  0x88000000ul

static void test_amo(int h) {
  const int n = 2000 * SCALE;
  for (int i = 0; i < n; i++) __atomic_add_fetch(&amo_counter, 1, __ATOMIC_RELAXED);
  barrier(NHARTS);
  if (h == 0) CHECK(amo_counter == (uint32_t)(n * NHARTS), "amo_counter=%u expect %u", amo_counter, n * NHARTS);
  barrier(NHARTS);
}

static void test_lrsc(int h) {
  const int n = 1000 * SCALE;
  for (int i = 0; i < n; i++) {
    uint64_t old, tmp;
    asm volatile (
      "1: lr.d %0, (%2)\n"
      "   addi %1, %0, 1\n"
      "   sc.d %1, %1, (%2)\n"
      "   bnez %1, 1b\n"
      : "=&r"(old), "=&r"(tmp) : "r"(&lrsc_counter) : "memory");
  }
  barrier(NHARTS);
  if (h == 0) CHECK(lrsc_counter == (uint64_t)n * NHARTS, "lrsc_counter=%lu expect %lu", lrsc_counter, (uint64_t)n * NHARTS);
  barrier(NHARTS);
}

static void test_lock(int h) {
  const int n = 300 * SCALE;
  for (int i = 0; i < n; i++) {
    lock_acquire(&big_lock);
    uint64_t base = locked_data[0];
    for (int k = 0; k < 32; k++) {
      CHECK(locked_data[k] == base + k, "locked_data[%d]=%lx base=%lx", k, locked_data[k], base);
      locked_data[k] = base + 1 + k;
    }
    lock_release(&big_lock);
  }
  barrier(NHARTS);
  if (h == 0) CHECK(locked_data[0] == (uint64_t)n * NHARTS, "locked_data[0]=%lu expect %lu", locked_data[0], (uint64_t)n * NHARTS);
  barrier(NHARTS);
}

static void test_false_sharing(int h) {
  const int n = 3000 * SCALE;
  for (int i = 0; i < n; i++) false_share[h] = false_share[h] + 1;
  barrier(NHARTS);
  if (h == 0)
    for (int k = 0; k < NHARTS; k++) CHECK(false_share[k] == (uint64_t)n, "false_share[%d]=%lu", k, false_share[k]);
  barrier(NHARTS);
}

/* Hart h writes 8 lines and publishes a sequence number; hart h+1 checks them. */
static void test_message_passing(int h) {
  if (NHARTS < 2) return;
  const int rounds = 200 * SCALE;
  int src = (h + NHARTS - 1) % NHARTS;
  for (int r = 1; r <= rounds; r++) {
    for (int k = 0; k < 64; k++) mailbox[h][k] = mix(((uint64_t)h << 40) | ((uint64_t)r << 8) | k);
    __atomic_store_n(&mailbox_seq[h][0], r, __ATOMIC_RELEASE);
    while (__atomic_load_n(&mailbox_seq[src][0], __ATOMIC_ACQUIRE) < (uint64_t)r) ;
    for (int k = 0; k < 64; k++) {
      uint64_t want = mix(((uint64_t)src << 40) | ((uint64_t)r << 8) | k);
      uint64_t got = mailbox[src][k];
      CHECK(got == want, "round %d from h%d word %d: got %lx want %lx", r, src, k, got, want);
      if (got != want) break;
    }
    barrier(NHARTS); /* nobody overwrites a mailbox that is still being read */
  }
}

/* Each hart fills a region larger than the LLC, then verifies its neighbour's. */
static void test_sweep(int h) {
  volatile uint64_t *mine = (volatile uint64_t *)(SWEEP_BASE + (uint64_t)h * SWEEP_BYTES);
  for (uint64_t i = 0; i < SWEEP_BYTES / 8; i += 1) mine[i] = mix(((uint64_t)h << 48) ^ i);
  barrier(NHARTS);
  int o = (h + 1) % NHARTS;
  volatile uint64_t *other = (volatile uint64_t *)(SWEEP_BASE + (uint64_t)o * SWEEP_BYTES);
  int bad = 0;
  for (uint64_t i = 0; i < SWEEP_BYTES / 8 && bad < 4; i++) {
    uint64_t want = mix(((uint64_t)o << 48) ^ i);
    if (other[i] != want) { CHECK(0, "sweep h%d[%lx] got %lx want %lx", o, i, other[i], want); bad++; }
  }
  barrier(NHARTS);
  /* read-modify-write the neighbour's region (lines move between caches dirty) */
  for (uint64_t i = 0; i < SWEEP_BYTES / 8; i += 8) other[i] = other[i] + 1;
  barrier(NHARTS);
  bad = 0;
  for (uint64_t i = 0; i < SWEEP_BYTES / 8 && bad < 4; i++) {
    uint64_t want = mix(((uint64_t)h << 48) ^ i) + ((i & 7) == 0);
    if (mine[i] != want) { CHECK(0, "sweep2 mine[%lx] got %lx want %lx", i, mine[i], want); bad++; }
  }
  barrier(NHARTS);
}

/* Front-bus DMA (uncached RN) against data held dirty / clean in the D$. */
#define DMA_SRC 0x8a000000ul
#define DMA_DST 0x8a100000ul
static void test_dma(int h) {
  if (h != 0) { barrier(NHARTS); return; }
  for (int round = 0; round < 4 * SCALE; round++) {
    uint64_t len = 64 * (1 + round % 4) * 16;  /* 1-4 KiB */
    uint64_t off = (round * 24) & 0x3f;       /* misaligned copies */
    volatile uint8_t *src = (volatile uint8_t *)DMA_SRC;
    volatile uint8_t *dst = (volatile uint8_t *)DMA_DST;
    for (uint64_t i = 0; i < len + 128; i++) dst[i] = 0xee;        /* dst cached (dirty) */
    for (uint64_t i = 0; i < len; i++) src[off + i] = (uint8_t)mix(round * 4096 + i);   /* src dirty in D$ */
    dma_copy(DMA_DST + off, DMA_SRC + off, len);
    for (uint64_t i = 0; i < len; i++) {
      uint8_t want = (uint8_t)mix(round * 4096 + i);
      if (dst[off + i] != want) { CHECK(0, "dma round %d byte %lu got %x want %x", round, i, dst[off + i], want); break; }
    }
    for (uint64_t i = 0; i < off; i++) CHECK(dst[i] == 0xee, "dma clobbered byte %lu below dst", i);
    for (uint64_t i = off + len; i < len + 128; i++) if (dst[i] != 0xee) { CHECK(0, "dma clobbered byte %lu above dst", i); break; }
  }
  barrier(NHARTS);
}

/* Code written through the D$ must be fetched by the I$ (uncached RN) after fence.i. */
static uint32_t jit_buf[64] __attribute__((aligned(LINE)));
static void test_selfmod(int h) {
  if (h != 0) return;
  for (int i = 0; i < 50 * SCALE; i++) {
    int imm = (i * 37) & 0x7ff;
    uint32_t *p = jit_buf + (i % 4) * 16;
    p[0] = 0x00000513u | ((uint32_t)imm << 20);  /* addi a0, zero, imm */
    p[1] = 0x00008067u;                          /* ret */
    asm volatile ("fence.i" ::: "memory");
    int r = ((int (*)(void))p)();
    CHECK(r == imm, "selfmod iteration %d: got %d want %d", i, r, imm);
  }
}

/* Random false-sharing stress: line i, word h belongs to hart h and only ever
 * increases. Readers check that another hart's word never goes backwards
 * (stale data, lost write-back) and owners check their final values. */
#ifndef RAND_LINES
#define RAND_LINES 1024                 /* 64 KiB: > L1, contended */
#endif
#ifndef RAND_OPS
#define RAND_OPS (20000 * SCALE)
#endif
static volatile uint64_t rand_pool[RAND_LINES][8] __attribute__((aligned(LINE)));
static uint32_t rand_mine[NHARTS][RAND_LINES];
static uint32_t rand_seen[NHARTS][RAND_LINES][NHARTS];
static void test_random(int h) {
  uint64_t x = 0x9e3779b97f4a7c15ull * (h + 1);
  for (int op = 0; op < RAND_OPS; op++) {
    x ^= x << 13; x ^= x >> 7; x ^= x << 17;
    unsigned line = (x >> 8) % RAND_LINES;
    unsigned k = (x >> 40) % 4;
    if (k == 0) {                                  /* bump my word */
      uint64_t v = rand_pool[line][h];
      CHECK(v == rand_mine[h][line], "random: my word line %u = %lx, expected %x", line, v, rand_mine[h][line]);
      rand_pool[line][h] = v + 1;
      rand_mine[h][line] = (uint32_t)v + 1;
    } else if (k == 1) {                           /* amo on my word */
      uint64_t v = __atomic_fetch_add(&rand_pool[line][h], 1, __ATOMIC_RELAXED);
      CHECK(v == rand_mine[h][line], "random: amo line %u old %lx expected %x", line, v, rand_mine[h][line]);
      rand_mine[h][line] = (uint32_t)v + 1;
    } else {                                       /* observe someone's word */
      unsigned o = (x >> 52) % NHARTS;
      uint64_t v = rand_pool[line][o];
      if (o == (unsigned)h) CHECK(v == rand_mine[h][line], "random: reread line %u = %lx", line, v);
      else CHECK(v >= rand_seen[h][line][o], "random: line %u hart %u went back %x -> %lx", line, o,
                 rand_seen[h][line][o], v);
      rand_seen[h][line][o] = (uint32_t)v;
    }
    if (fails) break;
  }
  barrier(NHARTS);
  for (int l = 0; l < RAND_LINES && !fails; l++)
    CHECK(rand_pool[l][h] == rand_mine[h][l], "random: final line %d = %lx, expected %x", l, rand_pool[l][h], rand_mine[h][l]);
  barrier(NHARTS);
}

int main(int h) {
  if (h >= NHARTS) for (;;) asm volatile ("wfi");
  if (h == 0) {
    printf("cohtest: %d harts, scale %d\n", NHARTS, SCALE);
    for (int k = 0; k < 32; k++) locked_data[k] = k;
  }
  barrier(NHARTS);
  struct { const char *name; void (*fn)(int); } tests[] = {
    {"amo", test_amo}, {"lrsc", test_lrsc}, {"lock", test_lock}, {"false_sharing", test_false_sharing},
    {"message_passing", test_message_passing}, {"selfmod", test_selfmod}, {"dma", test_dma}, {"sweep", test_sweep},
    {"random", test_random},
  };
  for (unsigned t = 0; t < sizeof(tests) / sizeof(tests[0]); t++) {
    if (!((TESTS >> t) & 1)) continue;
    unsigned long c0 = rdcycle();
    tests[t].fn(h);
    barrier(NHARTS);
    if (h == 0) printf("  %-16s %s (%lu cycles)\n", tests[t].name, fails ? "FAILED" : "ok", rdcycle() - c0);
    if (fails) break;
  }
  barrier(NHARTS);
  if (h == 0) {
    printf(fails ? "cohtest FAILED (%d)\n" : "cohtest PASSED\n", fails);
    exit(fails ? 1 : 0);
  }
  for (;;) asm volatile ("wfi");
}
