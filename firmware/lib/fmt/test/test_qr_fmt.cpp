// qr_fmt against the host C library: every case must produce the same bytes and the
// same return value as snprintf (glibc rounds %f exactly, ties to even).
#include <gtest/gtest.h>

#include <cfloat>
#include <climits>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <random>
#include <string>

#include "qr_fmt.h"

// These tests feed deliberately odd formats (ignored flags, %n, a NULL %s, a trailing %)
// to both implementations, which is exactly what -Wformat exists to flag.
#pragma GCC diagnostic ignored "-Wformat"
#pragma GCC diagnostic ignored "-Wformat-extra-args"
#pragma GCC diagnostic ignored "-Wformat-overflow"
#pragma GCC diagnostic ignored "-Wformat-truncation"

namespace {

// Same format and arguments through both implementations.
#define EXPECT_SAME(...)                                           \
  do {                                                             \
    char ours[512], ref[512];                                      \
    const int n_ours = qr_snprintf(ours, sizeof ours, __VA_ARGS__); \
    const int n_ref = std::snprintf(ref, sizeof ref, __VA_ARGS__); \
    EXPECT_STREQ(ours, ref) << "format: " << #__VA_ARGS__;         \
    EXPECT_EQ(n_ours, n_ref) << "format: " << #__VA_ARGS__;        \
  } while (0)

std::string ours_f(int prec, double x) {
  char b[128];
  qr_snprintf(b, sizeof b, "%.*f", prec, x);
  return b;
}

std::string ref_f(int prec, double x) {
  char b[512];
  std::snprintf(b, sizeof b, "%.*f", prec, x);
  return b;
}

}  // namespace

TEST(Fmt, PlainTextAndPercent) {
  EXPECT_SAME("hello");
  EXPECT_SAME("100%% sure");
  EXPECT_SAME("%s|%c|%%", "abc", 'z');
}

TEST(Fmt, SignedIntegers) {
  for (int v : {0, 1, -1, 42, -42, 123456, INT_MAX, INT_MIN}) {
    EXPECT_SAME("%d", v);
    EXPECT_SAME("%i", v);
    EXPECT_SAME("[%8d]", v);
    EXPECT_SAME("[%-8d]", v);
    EXPECT_SAME("[%08d]", v);
    EXPECT_SAME("[%+d]", v);
    EXPECT_SAME("[% d]", v);
    EXPECT_SAME("[%.5d]", v);
    EXPECT_SAME("[%8.5d]", v);
    EXPECT_SAME("[%08.5d]", v);  // '0' ignored with a precision
    EXPECT_SAME("[%-+8d]", v);
    EXPECT_SAME("[%.0d]", v);
  }
  EXPECT_SAME("%ld %ld", LONG_MAX, LONG_MIN);
  EXPECT_SAME("%lld %lld", LLONG_MAX, LLONG_MIN);
  EXPECT_SAME("%hd %hhd", (short)-1234, (signed char)-100);
  EXPECT_SAME("%hd %hhd", 70000, 300);  // truncated to short / char like libc
  EXPECT_SAME("%zd %jd %td", (std::size_t)12345, (intmax_t)-9, (ptrdiff_t)-77);
}

TEST(Fmt, UnsignedHexOctal) {
  for (unsigned v : {0u, 1u, 7u, 8u, 255u, 0xDEADBEEFu, UINT_MAX}) {
    EXPECT_SAME("%u %x %X %o", v, v, v, v);
    EXPECT_SAME("[%#x] [%#X] [%#o]", v, v, v);
    EXPECT_SAME("[%#10x] [%#010x] [%-#10x]", v, v, v);
    EXPECT_SAME("[%.0u] [%.0x] [%#.0o]", v, v, v);
    EXPECT_SAME("[%08.3x]", v);
  }
  EXPECT_SAME("%lu %lx %llu %llX", ULONG_MAX, ULONG_MAX, ULLONG_MAX, ULLONG_MAX);
  EXPECT_SAME("%hu %hhx %zu", (unsigned short)65535, (unsigned char)0xAB, SIZE_MAX);
}

TEST(Fmt, WidthAndPrecisionFromArguments) {
  EXPECT_SAME("[%*d]", 6, 42);
  EXPECT_SAME("[%*d]", -6, 42);  // negative width = left-justify
  EXPECT_SAME("[%.*d]", 4, 7);
  EXPECT_SAME("[%.*d]", -1, 7);  // negative precision = none
  EXPECT_SAME("[%*.*f]", 10, 3, 3.14159);
}

TEST(Fmt, StringsAndChars) {
  EXPECT_SAME("[%s]", "");
  EXPECT_SAME("[%10s] [%-10s] [%.2s] [%10.3s]", "quad", "quad", "quad", "quadrotor");
  EXPECT_SAME("[%c] [%3c] [%-3c]", 'a', 'b', 'c');
  EXPECT_SAME("[%s]", static_cast<const char*>(nullptr));
}

TEST(Fmt, Pointers) {
  int x = 0;
  EXPECT_SAME("%p", static_cast<void*>(&x));
  EXPECT_SAME("[%20p] [%-20p]", static_cast<void*>(&x), static_cast<void*>(&x));
  EXPECT_SAME("%p", static_cast<void*>(nullptr));
}

TEST(Fmt, FloatFlagsAndSpecials) {
  for (double v : {0.0, -0.0, 1.0, -1.5, 3.14159265358979, -273.15, 1e-7, 123456789.125}) {
    EXPECT_SAME("%f", v);
    EXPECT_SAME("%F", v);
    EXPECT_SAME("[%12.3f] [%-12.3f] [%012.3f] [%+.2f] [% .2f]", v, v, v, v, v);
    EXPECT_SAME("[%.0f] [%#.0f] [%.10f]", v, v, v);
  }
  for (double v : {INFINITY, -INFINITY, NAN}) {
    EXPECT_SAME("[%f] [%F] [%8f] [%-8f] [%08f] [%+f]", v, v, v, v, v, v);
  }
  EXPECT_SAME("%f", -NAN);
  EXPECT_SAME("%.3f", static_cast<double>(1.1f));  // float argument promoted, as on the MCU
}

TEST(Fmt, FloatTiesRoundToEven) {
  EXPECT_SAME("%.0f %.0f %.0f %.0f %.0f", 0.5, 1.5, 2.5, -2.5, 3.5);
  EXPECT_SAME("%.2f %.2f %.2f", 0.125, 0.375, 1.005);  // 1.005 is just below the tie
  EXPECT_SAME("%.1f %.1f", 0.25, 0.35);
  // Every x = odd / 2^(p+1) is an exact decimal midpoint at precision p.
  std::mt19937_64 rng(1);
  for (int p = 0; p <= 12; ++p) {
    for (int i = 0; i < 2000; ++i) {
      const double odd = static_cast<double>((rng() >> 12) | 1);
      const double x = std::ldexp(odd, -(p + 1)) * ((i & 1) ? -1.0 : 1.0);
      if (std::fabs(x) >= 1e18) continue;
      ASSERT_EQ(ours_f(p, x), ref_f(p, x)) << "p=" << p << " x=" << x;
    }
  }
}

TEST(Fmt, FloatCarriesIntoTheIntegerPart) {
  EXPECT_SAME("%.3f %.3f %.0f %.2f", 9.9996, 999.9999, 9.5, -0.999);
}

TEST(Fmt, SubnormalsAndTinyValues) {
  for (double v : {DBL_MIN, DBL_TRUE_MIN, 5e-324, 1e-300, 2.2250738585072009e-308, 1e-18, 5e-18}) {
    EXPECT_SAME("%.17f", v);
    EXPECT_SAME("%f", v);
  }
}

TEST(Fmt, RandomDoublesMatchLibcExactly) {
  // Log-uniform magnitudes from 1e-20 to 1e18, every precision the formatter supports,
  // plus raw bit patterns: 200k comparisons.
  std::mt19937_64 rng(42);
  std::uniform_real_distribution<double> mag(-20.0, 18.0);
  for (int i = 0; i < 100000; ++i) {
    const double x = std::pow(10.0, mag(rng)) * ((rng() & 1) ? -1.0 : 1.0);
    const int p = static_cast<int>(rng() % 18);
    ASSERT_EQ(ours_f(p, x), ref_f(p, x)) << "p=" << p << " x=" << x;
  }
  int tested = 0;
  while (tested < 100000) {
    const std::uint64_t bits = rng();
    double x;
    std::memcpy(&x, &bits, sizeof x);
    if (!std::isfinite(x) || std::fabs(x) >= 1.8e19) continue;
    const int p = static_cast<int>(rng() % 18);
    ASSERT_EQ(ours_f(p, x), ref_f(p, x)) << "p=" << p << " bits=" << std::hex << bits;
    ++tested;
  }
}

TEST(Fmt, DocumentedLimits) {
  char b[64];
  qr_snprintf(b, sizeof b, "%.2f", 3e19);  // beyond 2^64
  EXPECT_STREQ(b, "ovf");
  qr_snprintf(b, sizeof b, "%.25f", 0.5);  // precision capped at 17
  EXPECT_STREQ(b, "0.50000000000000000");
  qr_snprintf(b, sizeof b, "%e|%g|%n", 1.0, 2.0);  // unsupported: copied through
  EXPECT_STREQ(b, "%e|%g|%n");
  qr_snprintf(b, sizeof b, "abc%");
  EXPECT_STREQ(b, "abc%");
}

TEST(Fmt, TruncationFollowsSnprintf) {
  char b[8];
  std::memset(b, 'x', sizeof b);
  EXPECT_EQ(qr_snprintf(b, sizeof b, "%s", "quadrotor"), 9);
  EXPECT_STREQ(b, "quadrot");
  EXPECT_EQ(qr_snprintf(b, 1, "%d", 12345), 5);
  EXPECT_STREQ(b, "");
  EXPECT_EQ(qr_snprintf(nullptr, 0, "%d", 12345), 5);  // size query
}

TEST(Fmt, SinkGetsEveryCharacter) {
  std::string s;
  const int n = qr_format([](char c, void* ctx) { static_cast<std::string*>(ctx)->push_back(c); },
                          &s, "t=%lu.%03lu s, %.1f", 12ul, 34ul, 168000.0);
  EXPECT_EQ(s, "t=12.034 s, 168000.0");
  EXPECT_EQ(n, static_cast<int>(s.size()));
}
