#ifndef QR_FMT_H
#define QR_FMT_H
/* Heap-free, reentrant printf-style formatting for the firmware (and the host tests).
 *
 * Why not newlib's printf: it allocates its stdio buffers with malloc on first use, is not
 * reentrant across RTOS tasks without extra hooks, and needs `-u _printf_float` plus
 * double-precision soft-float routines for %f. This formatter has no state, no heap, and
 * formats %f with integer arithmetic only (it decomposes the IEEE-754 bits), so the
 * Cortex-M4 never executes a double-precision operation to print a number.
 *
 * Supported: %[flags][width][.precision][length]conversion
 *   flags      - + space 0 #
 *   width      decimal or *          precision  .decimal or .*
 *   length     hh h l ll z j t
 *   conversion d i u o x X c s p f F %
 * %f is exact and correctly rounded (ties to even, as glibc) for |x| < 2^64 and
 * precision <= 17; larger magnitudes print as "ovf" and the precision is capped at 17.
 * %e / %g / %a are not supported: the specifier is copied to the output unchanged.
 * Output and return values follow C99 snprintf (return = length the full output needs). */
#include <stdarg.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

#if defined(__GNUC__)
#define QR_FMT_PRINTF(fmt_idx, arg_idx) __attribute__((format(printf, fmt_idx, arg_idx)))
#else
#define QR_FMT_PRINTF(fmt_idx, arg_idx)
#endif

/* Character sink: called once per output character. */
typedef void (*qr_fmt_putc_fn)(char c, void *ctx);

/* Format to a sink; returns the number of characters produced. */
int qr_vformat(qr_fmt_putc_fn putc, void *ctx, const char *fmt, va_list ap);
int qr_format(qr_fmt_putc_fn putc, void *ctx, const char *fmt, ...) QR_FMT_PRINTF(3, 4);

/* snprintf semantics: writes at most n-1 characters plus a terminating NUL (if n > 0). */
int qr_vsnprintf(char *buf, size_t n, const char *fmt, va_list ap);
int qr_snprintf(char *buf, size_t n, const char *fmt, ...) QR_FMT_PRINTF(3, 4);

#ifdef __cplusplus
}
#endif

#endif /* QR_FMT_H */
