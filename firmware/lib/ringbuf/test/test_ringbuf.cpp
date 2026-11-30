#include <gtest/gtest.h>

#include <atomic>
#include <cstdint>
#include <cstring>
#include <string>
#include <thread>
#include <vector>

#include "ringbuf.h"

namespace {
const uint8_t* bytes(const char* s) { return reinterpret_cast<const uint8_t*>(s); }
}  // namespace

TEST(Ringbuf, RejectsNonPowerOfTwo) {
  uint8_t mem[24];
  ringbuf_t r;
  EXPECT_FALSE(ringbuf_init(&r, mem, 24));
  EXPECT_FALSE(ringbuf_init(&r, mem, 0));
  EXPECT_TRUE(ringbuf_init(&r, mem, 16));
}

TEST(Ringbuf, FifoOrderAcrossWrap) {
  uint8_t mem[8];
  ringbuf_t r;
  ringbuf_init(&r, mem, 8);
  uint8_t out[8];
  EXPECT_EQ(ringbuf_write(&r, bytes("abcdef"), 6), 6u);
  EXPECT_EQ(ringbuf_read(&r, out, 4), 4u);  // tail at 4
  EXPECT_EQ(ringbuf_write(&r, bytes("ghijkl"), 6), 6u);  // wraps
  EXPECT_EQ(ringbuf_used(&r), 8u);
  EXPECT_EQ(ringbuf_free(&r), 0u);
  EXPECT_EQ(ringbuf_read(&r, out, 8), 8u);
  EXPECT_EQ(std::string(reinterpret_cast<char*>(out), 8), "efghijkl");
}

TEST(Ringbuf, WritesAreAllOrNothingAndDropsAreCounted) {
  uint8_t mem[8];
  ringbuf_t r;
  ringbuf_init(&r, mem, 8);
  EXPECT_EQ(ringbuf_write(&r, bytes("12345"), 5), 5u);
  EXPECT_EQ(ringbuf_write(&r, bytes("6789"), 4), 0u);  // 3 free: refused whole
  EXPECT_EQ(r.dropped, 4u);
  EXPECT_EQ(ringbuf_write(&r, bytes("678"), 3), 3u);   // fits exactly
  uint8_t out[8];
  EXPECT_EQ(ringbuf_read(&r, out, 8), 8u);
  EXPECT_EQ(std::memcmp(out, "12345678", 8), 0);
}

TEST(Ringbuf, ContiguousPeekStopsAtTheEndOfTheBuffer) {
  uint8_t mem[8];
  ringbuf_t r;
  ringbuf_init(&r, mem, 8);
  uint8_t out[8];
  ringbuf_write(&r, bytes("abcdef"), 6);
  ringbuf_read(&r, out, 5);               // tail at 5
  ringbuf_write(&r, bytes("ghij"), 4);    // "f" "gh" at 5..7, "ij" at 0..1
  const uint8_t* p;
  EXPECT_EQ(ringbuf_peek_contiguous(&r, &p), 3u);  // f g h, up to the end
  EXPECT_EQ(std::memcmp(p, "fgh", 3), 0);
  ringbuf_consume(&r, 3);
  EXPECT_EQ(ringbuf_peek_contiguous(&r, &p), 2u);  // then i j from the start
  EXPECT_EQ(p, mem);
  ringbuf_consume(&r, 2);
  EXPECT_EQ(ringbuf_peek_contiguous(&r, &p), 0u);
}

TEST(Ringbuf, IndicesSurviveUint32WrapAround) {
  uint8_t mem[16];
  ringbuf_t r;
  ringbuf_init(&r, mem, 16);
  r.head = UINT32_MAX - 5;  // as after ~4 GB of traffic
  r.tail = UINT32_MAX - 5;
  uint8_t out[16];
  for (int k = 0; k < 4; ++k) {
    ASSERT_EQ(ringbuf_write(&r, bytes("0123456789"), 10), 10u);
    ASSERT_EQ(ringbuf_used(&r), 10u);
    ASSERT_EQ(ringbuf_read(&r, out, 16), 10u);
    ASSERT_EQ(std::memcmp(out, "0123456789", 10), 0);
  }
}

TEST(Ringbuf, ProducerAndConsumerThreadsLoseNothing) {
  // One writer, one reader, no lock: every byte arrives once, in order.
  std::vector<uint8_t> mem(64);
  ringbuf_t r;
  ringbuf_init(&r, mem.data(), 64);
  constexpr uint32_t kTotal = 2'000'000;
  std::thread producer([&] {
    uint8_t chunk[7];
    uint32_t sent = 0;
    while (sent < kTotal) {
      const uint32_t n = std::min<uint32_t>(7, kTotal - sent);
      for (uint32_t i = 0; i < n; ++i) chunk[i] = static_cast<uint8_t>((sent + i) * 31u);
      if (ringbuf_write(&r, chunk, n) == n) sent += n;
    }
  });
  uint32_t got = 0, errors = 0;
  uint8_t buf[13];
  while (got < kTotal) {
    const uint32_t n = ringbuf_read(&r, buf, sizeof buf);
    for (uint32_t i = 0; i < n; ++i) errors += buf[i] != static_cast<uint8_t>((got + i) * 31u);
    got += n;
  }
  producer.join();
  EXPECT_EQ(errors, 0u);
  EXPECT_EQ(ringbuf_used(&r), 0u);
}
