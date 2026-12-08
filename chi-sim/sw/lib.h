#ifndef SW_LIB_H
#define SW_LIB_H
#include <stdint.h>
#include <stddef.h>
#include <stdarg.h>

#define SIMCTRL_BASE 0x60000000ul
#define UART_BASE    0x60100000ul
#define DMA_BASE     0x60200000ul
/* Page shared by all images (print lock, per-hart flags). Plain DRAM, zero at start. */
#define SHARED_BASE  0x8f000000ul

#define read_csr(reg) ({ unsigned long __v; asm volatile ("csrr %0, " #reg : "=r"(__v)); __v; })
static inline unsigned long rdcycle(void) { unsigned long c; asm volatile ("rdcycle %0" : "=r"(c)); return c; }
static inline unsigned long rdinstret(void) { unsigned long c; asm volatile ("rdinstret %0" : "=r"(c)); return c; }
static inline int hartid(void) { return (int)read_csr(mhartid); }

void putch(char c);
int printf(const char *fmt, ...);
int vprintf(const char *fmt, va_list ap);
int snprintf(char *buf, size_t n, const char *fmt, ...);
void __attribute__((noreturn)) exit(int code);
void *memset(void *d, int c, size_t n);
void *memcpy(void *d, const void *s, size_t n);
int memcmp(const void *a, const void *b, size_t n);
size_t strlen(const char *s);

void lock_acquire(volatile int *l);
void lock_release(volatile int *l);
/* Sense-reversing barrier over `n` harts, state in the shared page. */
void barrier(int n);

/* Copy `len` bytes with the DMA engine on the L2 frontend port (coherent). */
void dma_copy(uint64_t dst, uint64_t src, uint64_t len);
#endif
