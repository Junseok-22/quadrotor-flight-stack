#include "qr_fmt.h"

#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#define QR_FMT_MAX_FLOAT_PREC 17

typedef struct {
  qr_fmt_putc_fn putc;
  void *ctx;
  int count;
} out_t;

typedef struct {
  bool left, plus, space, zero, alt;
  int width;      /* minimum field width */
  int prec;       /* -1: not given */
} spec_t;

static void put(out_t *o, char c) {
  o->putc(c, o->ctx);
  ++o->count;
}

static void put_n(out_t *o, char c, int n) {
  for (int i = 0; i < n; ++i) put(o, c);
}

static void put_s(out_t *o, const char *s, int n) {
  for (int i = 0; i < n; ++i) put(o, s[i]);
}

/* Emit [prefix][zeros][body] in a field of s->width, honouring '-' and '0'. */
static void emit_field(out_t *o, const spec_t *s, const char *prefix, int prefix_len,
                       int zeros, const char *body, int body_len, bool zero_pad_ok) {
  const int len = prefix_len + zeros + body_len;
  const int pad = s->width > len ? s->width - len : 0;
  if (!s->left && !(s->zero && zero_pad_ok)) put_n(o, ' ', pad);
  put_s(o, prefix, prefix_len);
  if (!s->left && s->zero && zero_pad_ok) put_n(o, '0', pad);
  put_n(o, '0', zeros);
  put_s(o, body, body_len);
  if (s->left) put_n(o, ' ', pad);
}

static int utoa_rev(uint64_t v, unsigned base, bool upper, char *buf) {
  const char *digits = upper ? "0123456789ABCDEF" : "0123456789abcdef";
  int n = 0;
  do {
    buf[n++] = digits[v % base];
    v /= base;
  } while (v != 0);
  return n;
}

static void emit_int(out_t *o, const spec_t *s, uint64_t mag, bool neg, unsigned base,
                     bool upper, bool is_signed) {
  char rev[24], body[24];
  int n = 0;
  if (!(s->prec == 0 && mag == 0)) n = utoa_rev(mag, base, upper, rev);
  for (int i = 0; i < n; ++i) body[i] = rev[n - 1 - i];

  char prefix[3] = {0, 0, 0};
  int plen = 0;
  if (is_signed) {
    if (neg) prefix[plen++] = '-';
    else if (s->plus) prefix[plen++] = '+';
    else if (s->space) prefix[plen++] = ' ';
  }
  int zeros = s->prec > n ? s->prec - n : 0;
  if (s->alt) {
    if (base == 16 && mag != 0) {
      prefix[plen++] = '0';
      prefix[plen++] = upper ? 'X' : 'x';
    } else if (base == 8 && zeros == 0 && (n == 0 || body[0] != '0')) {
      zeros = 1; /* octal '#': force a leading zero */
    }
  }
  /* C: the '0' flag is ignored when a precision is given for an integer conversion. */
  emit_field(o, s, prefix, plen, zeros, body, n, s->prec < 0);
}

/* 64 x 64 -> 128-bit product with 32-bit pieces (32-bit ARM has no __int128). */
static void mul_64x64(uint64_t a, uint64_t b, uint64_t *hi, uint64_t *lo) {
  const uint64_t a0 = a & 0xFFFFFFFFu, a1 = a >> 32, b0 = b & 0xFFFFFFFFu, b1 = b >> 32;
  const uint64_t p00 = a0 * b0, p01 = a0 * b1, p10 = a1 * b0, p11 = a1 * b1;
  const uint64_t mid = (p00 >> 32) + (p01 & 0xFFFFFFFFu) + (p10 & 0xFFFFFFFFu);
  *lo = (p00 & 0xFFFFFFFFu) | (mid << 32);
  *hi = p11 + (p01 >> 32) + (p10 >> 32) + (mid >> 32);
}

/* Bit i of the 128-bit value (hi:lo), and whether any bit below i is set. */
static bool bit128(uint64_t hi, uint64_t lo, int i) {
  if (i >= 128) return false;
  return i >= 64 ? ((hi >> (i - 64)) & 1u) != 0 : ((lo >> i) & 1u) != 0;
}

static bool any_below128(uint64_t hi, uint64_t lo, int i) {
  if (i <= 0) return false;
  if (i <= 64) return (lo & (i == 64 ? ~UINT64_C(0) : (UINT64_C(1) << i) - 1)) != 0;
  if (lo != 0) return true;
  return i >= 128 ? hi != 0 : (hi & ((UINT64_C(1) << (i - 64)) - 1)) != 0;
}

static const uint64_t kPow5[QR_FMT_MAX_FLOAT_PREC + 1] = {
    1u, 5u, 25u, 125u, 625u, 3125u, 15625u, 78125u, 390625u, 1953125u, 9765625u,
    48828125u, 244140625u, 1220703125u, UINT64_C(6103515625), UINT64_C(30517578125),
    UINT64_C(152587890625), UINT64_C(762939453125)};

static const uint64_t kPow10[QR_FMT_MAX_FLOAT_PREC + 1] = {
    1u, 10u, 100u, 1000u, 10000u, 100000u, 1000000u, 10000000u, 100000000u, 1000000000u,
    UINT64_C(10000000000), UINT64_C(100000000000), UINT64_C(1000000000000),
    UINT64_C(10000000000000), UINT64_C(100000000000000), UINT64_C(1000000000000000),
    UINT64_C(10000000000000000), UINT64_C(100000000000000000)};

/* %f / %F from the IEEE-754 bits, exactly, with integer arithmetic only.
   x = m 2^e splits into an integer part ip (< 2^64) and a fraction f = frac / 2^k.
   The p fraction digits are floor(f 10^p) = floor(frac 5^p / 2^(k - p)): frac 5^p is
   at most 53 + 40 bits, so it is held exactly in 128 bits, and the bits shifted out
   decide the rounding (bit k-p-1 is the half, anything below it breaks a tie).
   Ties go to even, like glibc. */
static void emit_float(out_t *o, const spec_t *s, double x, bool upper) {
  uint64_t bits;
  memcpy(&bits, &x, sizeof bits);
  const bool neg = (bits >> 63) != 0;
  const int bexp = (int)((bits >> 52) & 0x7FF);
  const uint64_t mant = bits & ((UINT64_C(1) << 52) - 1);

  char prefix[2] = {0, 0};
  int plen = 0;
  if (neg) prefix[plen++] = '-';
  else if (s->plus) prefix[plen++] = '+';
  else if (s->space) prefix[plen++] = ' ';

  if (bexp == 0x7FF) {
    const char *t = mant ? (upper ? "NAN" : "nan") : (upper ? "INF" : "inf");
    emit_field(o, s, prefix, plen, 0, t, 3, false);
    return;
  }

  const uint64_t m = bexp ? (mant | (UINT64_C(1) << 52)) : mant;
  const int e = bexp ? bexp - 1075 : -1074;

  uint64_t ip = 0, frac = 0;
  int k = 0; /* fraction bits: f = frac / 2^k */
  if (m != 0 && e >= 0) {
    if (e > 11) { /* |x| >= 2^64 */
      emit_field(o, s, prefix, plen, 0, "ovf", 3, false);
      return;
    }
    ip = m << e;
  } else if (m != 0) {
    k = -e;
    if (k >= 64) {
      frac = m;
    } else {
      ip = m >> k;
      frac = m & ((UINT64_C(1) << k) - 1);
    }
  }

  int prec = s->prec < 0 ? 6 : s->prec;
  if (prec > QR_FMT_MAX_FLOAT_PREC) prec = QR_FMT_MAX_FLOAT_PREC;

  uint64_t q = 0; /* the prec fraction digits as an integer, < 10^prec */
  if (frac != 0) {
    uint64_t hi, lo;
    mul_64x64(frac, kPow5[prec], &hi, &lo);
    const int sh = k - prec; /* f 10^p = (hi:lo) / 2^sh */
    if (sh <= 0) {
      q = lo << -sh; /* exact: f 10^p is an integer below 10^p */
    } else {
      if (sh < 64) q = (lo >> sh) | (hi << (64 - sh));
      else if (sh < 128) q = hi >> (sh - 64);
      const bool half = bit128(hi, lo, sh - 1);
      const bool above = any_below128(hi, lo, sh - 1);
      const bool odd = ((prec > 0 ? q : ip) & 1u) != 0;
      if (half && (above || odd)) {
        if (prec > 0 && ++q == kPow10[prec]) {
          q = 0;
          ++ip;
        } else if (prec == 0) {
          ++ip; /* cannot overflow: ip <= 2^64 - 2^11 */
        }
      }
    }
  }

  char fd[QR_FMT_MAX_FLOAT_PREC];
  for (int i = prec - 1; i >= 0; --i) {
    fd[i] = (char)('0' + (int)(q % 10u));
    q /= 10u;
  }

  char rev[24], body[24 + 1 + QR_FMT_MAX_FLOAT_PREC];
  const int ni = utoa_rev(ip, 10, false, rev);
  int n = 0;
  for (int i = 0; i < ni; ++i) body[n++] = rev[ni - 1 - i];
  if (prec > 0 || s->alt) body[n++] = '.';
  for (int i = 0; i < prec; ++i) body[n++] = fd[i];
  emit_field(o, s, prefix, plen, 0, body, n, true);
}

int qr_vformat(qr_fmt_putc_fn putc, void *ctx, const char *fmt, va_list ap) {
  out_t o = {putc, ctx, 0};
  va_list args;
  va_copy(args, ap);

  for (const char *p = fmt; *p; ++p) {
    if (*p != '%') {
      put(&o, *p);
      continue;
    }
    const char *start = p++;
    spec_t s = {false, false, false, false, false, 0, -1};

    for (;; ++p) { /* flags */
      if (*p == '-') s.left = true;
      else if (*p == '+') s.plus = true;
      else if (*p == ' ') s.space = true;
      else if (*p == '0') s.zero = true;
      else if (*p == '#') s.alt = true;
      else break;
    }
    if (*p == '*') { /* width */
      s.width = va_arg(args, int);
      if (s.width < 0) {
        s.left = true;
        s.width = -s.width;
      }
      ++p;
    } else {
      while (*p >= '0' && *p <= '9') s.width = s.width * 10 + (*p++ - '0');
    }
    if (*p == '.') { /* precision */
      ++p;
      if (*p == '*') {
        s.prec = va_arg(args, int);
        if (s.prec < 0) s.prec = -1;
        ++p;
      } else {
        s.prec = 0;
        while (*p >= '0' && *p <= '9') s.prec = s.prec * 10 + (*p++ - '0');
      }
    }

    enum { L_INT, L_CHAR, L_SHORT, L_LONG, L_LLONG, L_SIZE, L_MAX, L_PTRDIFF } len = L_INT;
    if (p[0] == 'h' && p[1] == 'h') { len = L_CHAR; p += 2; }
    else if (*p == 'h') { len = L_SHORT; ++p; }
    else if (p[0] == 'l' && p[1] == 'l') { len = L_LLONG; p += 2; }
    else if (*p == 'l') { len = L_LONG; ++p; }
    else if (*p == 'z') { len = L_SIZE; ++p; }
    else if (*p == 'j') { len = L_MAX; ++p; }
    else if (*p == 't') { len = L_PTRDIFF; ++p; }

    switch (*p) {
      case 'd':
      case 'i': {
        int64_t v;
        switch (len) {
          case L_CHAR: v = (signed char)va_arg(args, int); break;
          case L_SHORT: v = (short)va_arg(args, int); break;
          case L_LONG: v = va_arg(args, long); break;
          case L_LLONG: v = va_arg(args, long long); break;
          case L_SIZE: v = (int64_t)va_arg(args, size_t); break;
          case L_MAX: v = va_arg(args, intmax_t); break;
          case L_PTRDIFF: v = va_arg(args, ptrdiff_t); break;
          default: v = va_arg(args, int); break;
        }
        const uint64_t mag = v < 0 ? (uint64_t)0 - (uint64_t)v : (uint64_t)v;
        emit_int(&o, &s, mag, v < 0, 10, false, true);
        break;
      }
      case 'u':
      case 'o':
      case 'x':
      case 'X': {
        uint64_t v;
        switch (len) {
          case L_CHAR: v = (unsigned char)va_arg(args, unsigned); break;
          case L_SHORT: v = (unsigned short)va_arg(args, unsigned); break;
          case L_LONG: v = va_arg(args, unsigned long); break;
          case L_LLONG: v = va_arg(args, unsigned long long); break;
          case L_SIZE: v = va_arg(args, size_t); break;
          case L_MAX: v = va_arg(args, uintmax_t); break;
          case L_PTRDIFF: v = (uint64_t)va_arg(args, ptrdiff_t); break;
          default: v = va_arg(args, unsigned); break;
        }
        const unsigned base = *p == 'o' ? 8u : (*p == 'u' ? 10u : 16u);
        s.plus = s.space = false;
        if (base == 10) s.alt = false;
        emit_int(&o, &s, v, false, base, *p == 'X', false);
        break;
      }
      case 'c': {
        const char c = (char)va_arg(args, int);
        emit_field(&o, &s, "", 0, 0, &c, 1, false);
        break;
      }
      case 's': {
        const char *str = va_arg(args, const char *);
        if (!str) str = "(null)";
        int n = 0;
        while (str[n] && (s.prec < 0 || n < s.prec)) ++n;
        emit_field(&o, &s, "", 0, 0, str, n, false);
        break;
      }
      case 'p': {
        const void *ptr = va_arg(args, const void *);
        if (!ptr) {
          emit_field(&o, &s, "", 0, 0, "(nil)", 5, false);
        } else {
          s.alt = true;
          s.plus = s.space = false;
          emit_int(&o, &s, (uint64_t)(uintptr_t)ptr, false, 16, false, false);
        }
        break;
      }
      case 'f':
      case 'F':
        emit_float(&o, &s, va_arg(args, double), *p == 'F');
        break;
      case '%':
        put(&o, '%');
        break;
      default: /* unsupported or truncated specifier: copy it through */
        put_s(&o, start, (int)(p - start) + (*p ? 1 : 0));
        if (!*p) --p;
        break;
    }
  }
  va_end(args);
  return o.count;
}

int qr_format(qr_fmt_putc_fn putc, void *ctx, const char *fmt, ...) {
  va_list ap;
  va_start(ap, fmt);
  const int n = qr_vformat(putc, ctx, fmt, ap);
  va_end(ap);
  return n;
}

typedef struct {
  char *buf;
  size_t cap, pos;
} sbuf_t;

static void sbuf_putc(char c, void *ctx) {
  sbuf_t *b = (sbuf_t *)ctx;
  if (b->cap > 0 && b->pos < b->cap - 1) b->buf[b->pos] = c;
  ++b->pos;
}

int qr_vsnprintf(char *buf, size_t n, const char *fmt, va_list ap) {
  sbuf_t b = {buf, n, 0};
  const int len = qr_vformat(sbuf_putc, &b, fmt, ap);
  if (n > 0) buf[b.pos < n - 1 ? b.pos : n - 1] = '\0';
  return len;
}

int qr_snprintf(char *buf, size_t n, const char *fmt, ...) {
  va_list ap;
  va_start(ap, fmt);
  const int len = qr_vsnprintf(buf, n, fmt, ap);
  va_end(ap);
  return len;
}
