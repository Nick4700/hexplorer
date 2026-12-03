#pragma once
// One writer, one reader, different cores: the reader always gets a whole value, never blocks the writer.
#include <atomic>
#include <string.h>

template <typename T>
class SeqLock {
 public:
  void write(const T& v) {
    uint32_t s = seq_.load(std::memory_order_relaxed);
    seq_.store(s + 1, std::memory_order_release);   // odd = writing
    std::atomic_thread_fence(std::memory_order_seq_cst);
    memcpy(buf_, &v, sizeof(T));
    std::atomic_thread_fence(std::memory_order_seq_cst);
    seq_.store(s + 2, std::memory_order_release);
  }
  // Returns false until the first write.
  bool read(T& out) const {
    for (int tries = 0; tries < 1000; ++tries) {
      uint32_t s1 = seq_.load(std::memory_order_acquire);
      if (s1 == 0) return false;
      if (s1 & 1) continue;
      std::atomic_thread_fence(std::memory_order_seq_cst);
      memcpy(&out, buf_, sizeof(T));
      std::atomic_thread_fence(std::memory_order_seq_cst);
      if (seq_.load(std::memory_order_acquire) == s1) return true;
    }
    return false;
  }
 private:
  std::atomic<uint32_t> seq_{0};
  alignas(8) unsigned char buf_[sizeof(T)];
};
