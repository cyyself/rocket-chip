#include "lib.h"

#define REG32(a) (*(volatile uint32_t *)(a))
#define REG64(a) (*(volatile uint64_t *)(a))

struct shared {
  volatile int print_lock;
  volatile int pad0[15];
  volatile int bar_count;
  volatile int pad1[15];
  volatile int bar_sense;
  volatile int pad2[15];
};
#define SHARED ((struct shared *)SHARED_BASE)

void putch(char c) {
  while (REG32(UART_BASE + 8) & (1 << 3)) ;   /* uartlite TX FIFO full */
  REG32(UART_BASE + 4) = (uint8_t)c;
}

void lock_acquire(volatile int *l) {
  while (__atomic_exchange_n(l, 1, __ATOMIC_ACQUIRE)) {
    while (*l) ;
  }
}
void lock_release(volatile int *l) { __atomic_store_n(l, 0, __ATOMIC_RELEASE); }

void barrier(int n) {
  static __thread int dummy;  /* unused; keeps the API simple */
  (void)dummy;
  int sense = !__atomic_load_n(&SHARED->bar_sense, __ATOMIC_ACQUIRE);
  if (__atomic_add_fetch(&SHARED->bar_count, 1, __ATOMIC_ACQ_REL) == n) {
    SHARED->bar_count = 0;
    __atomic_store_n(&SHARED->bar_sense, sense, __ATOMIC_RELEASE);
  } else {
    while (__atomic_load_n(&SHARED->bar_sense, __ATOMIC_ACQUIRE) != sense) ;
  }
}

void __attribute__((noreturn)) exit(int code) {
  asm volatile ("fence rw, rw" ::: "memory");
  REG64(SIMCTRL_BASE) = ((uint64_t)code << 1) | 1;
  for (;;) asm volatile ("wfi");
}

void trap_handler(unsigned long cause, unsigned long epc, unsigned long tval) {
  SHARED->print_lock = 0;
  printf("!!! hart %d trap: mcause=%lx mepc=%lx mtval=%lx\n", hartid(), cause, epc, tval);
  exit(3);
}

void *memset(void *d, int c, size_t n) { char *p = d; while (n--) *p++ = (char)c; return d; }
void *memcpy(void *d, const void *s, size_t n) { char *p = d; const char *q = s; while (n--) *p++ = *q++; return d; }
int memcmp(const void *a, const void *b, size_t n) {
  const unsigned char *x = a, *y = b;
  for (; n; n--, x++, y++) if (*x != *y) return *x - *y;
  return 0;
}
size_t strlen(const char *s) { size_t n = 0; while (s[n]) n++; return n; }

/* ---- minimal printf: %d %i %u %x %X %p %s %c, l/ll/z, width, '0', '-' ---- */
typedef void (*emit_fn)(char c, void *ctx);

static int fmt_core(emit_fn emit, void *ctx, const char *fmt, va_list ap) {
  int count = 0;
#define EMIT(ch) do { emit((ch), ctx); count++; } while (0)
  for (; *fmt; fmt++) {
    if (*fmt != '%') { EMIT(*fmt); continue; }
    fmt++;
    int left = 0, zero = 0, width = 0, lng = 0;
    for (;; fmt++) {
      if (*fmt == '-') left = 1;
      else if (*fmt == '0') zero = 1;
      else break;
    }
    while (*fmt >= '0' && *fmt <= '9') width = width * 10 + (*fmt++ - '0');
    while (*fmt == 'l' || *fmt == 'z') { lng++; fmt++; }
    char buf[24];
    int len = 0, neg = 0;
    const char *s = buf;
    unsigned long v;
    switch (*fmt) {
      case 'd': case 'i': {
        long x = lng ? va_arg(ap, long) : va_arg(ap, int);
        if (x < 0) { neg = 1; v = (unsigned long)(-x); } else v = (unsigned long)x;
        do { buf[len++] = '0' + v % 10; v /= 10; } while (v);
        break;
      }
      case 'u':
        v = lng ? va_arg(ap, unsigned long) : va_arg(ap, unsigned int);
        do { buf[len++] = '0' + v % 10; v /= 10; } while (v);
        break;
      case 'p': lng = 1; /* fallthrough */
      case 'x': case 'X':
        v = lng ? va_arg(ap, unsigned long) : va_arg(ap, unsigned int);
        do { int d = v & 15; buf[len++] = d < 10 ? '0' + d : (*fmt == 'X' ? 'A' : 'a') + d - 10; v >>= 4; } while (v);
        break;
      case 'c': buf[0] = (char)va_arg(ap, int); len = 1; break;
      case 's': s = va_arg(ap, const char *); if (!s) s = "(null)"; len = (int)strlen(s); break;
      case '%': buf[0] = '%'; len = 1; break;
      default: buf[0] = '?'; len = 1; break;
    }
    int numeric = (*fmt != 's' && *fmt != 'c' && *fmt != '%');
    int total = len + neg;
    if (!left && !zero) while (total < width) { EMIT(' '); width--; }
    if (neg) EMIT('-');
    if (!left && zero) while (total < width) { EMIT('0'); width--; }
    if (numeric) while (len) EMIT(buf[--len]);
    else for (int i = 0; i < len; i++) EMIT(s[i]);
    if (left) while (total < width) { EMIT(' '); width--; }
  }
  return count;
#undef EMIT
}

static void emit_uart(char c, void *ctx) { (void)ctx; if (c == '\n') putch('\r'); putch(c); }

int vprintf(const char *fmt, va_list ap) {
  lock_acquire(&SHARED->print_lock);
  int n = fmt_core(emit_uart, 0, fmt, ap);
  lock_release(&SHARED->print_lock);
  return n;
}

int printf(const char *fmt, ...) {
  va_list ap;
  va_start(ap, fmt);
  int n = vprintf(fmt, ap);
  va_end(ap);
  return n;
}

struct sbuf { char *p; size_t left; };
static void emit_buf(char c, void *ctx) {
  struct sbuf *b = ctx;
  if (b->left > 1) { *b->p++ = c; b->left--; }
}
int snprintf(char *buf, size_t n, const char *fmt, ...) {
  struct sbuf b = { buf, n };
  va_list ap;
  va_start(ap, fmt);
  int r = fmt_core(emit_buf, &b, fmt, ap);
  va_end(ap);
  if (n) *b.p = 0;
  return r;
}

void dma_copy(uint64_t dst, uint64_t src, uint64_t len) {
  while (REG64(DMA_BASE + 32)) ;
  REG64(DMA_BASE + 0) = src;
  REG64(DMA_BASE + 8) = dst;
  REG64(DMA_BASE + 16) = len;
  REG64(DMA_BASE + 24) = 1;
  while (REG64(DMA_BASE + 32)) ;
}
