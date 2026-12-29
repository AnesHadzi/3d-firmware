#pragma once
#include <cmath>
#include <cstdint>
#include <vector>
#include "mesh/parallel.hpp"
namespace scanner::mesh {
// A cube of the grid as one number: 21 bits per axis. Neighbors: key + step(a, b, c).
constexpr int64_t cell_step(int64_t a, int64_t b, int64_t c) { return ((a * (1 << 21)) + b) * (1 << 21) + c; }
constexpr uint64_t cell_key(int64_t i, int64_t j, int64_t k) { return uint64_t(cell_step(i + (1 << 20), j + (1 << 20), k + (1 << 20))); }
inline int cell_at(double v, double size) { return int(std::floor(v / size)); }
inline uint64_t cell_of(const float* p, double size) { return cell_key(cell_at(p[0], size), cell_at(p[1], size), cell_at(p[2], size)); }
constexpr uint64_t kNoKey = ~uint64_t(0);
constexpr uint32_t kNone = ~uint32_t(0);

// Open hash of 64-bit keys to 0, 1, 2, ... in the order they were added.
class KeyIndex {
 public:
  uint32_t add(uint64_t key) {
    if ((keys_.size() + 1) * 2 > slot_.size()) grow();
    size_t h = hash(key) & mask_;
    for (; slot_[h] != kNone; h = (h + 1) & mask_) if (keys_[slot_[h]] == key) return slot_[h];
    slot_[h] = uint32_t(keys_.size());
    keys_.push_back(key);
    return slot_[h];
  }
  uint32_t find(uint64_t key) const {
    if (slot_.empty()) return kNone;
    size_t h = hash(key) & mask_;
    for (; slot_[h] != kNone; h = (h + 1) & mask_) if (keys_[slot_[h]] == key) return slot_[h];
    return kNone;
  }
  const std::vector<uint64_t>& keys() const { return keys_; }
  size_t size() const { return keys_.size(); }
  static uint64_t hash(uint64_t k) { k *= 0x9E3779B97F4A7C15ull; return k ^ (k >> 32); }
 private:
  void grow() {
    slot_.assign(std::max<size_t>(64, slot_.size() * 2), kNone);
    mask_ = slot_.size() - 1;
    for (uint32_t i = 0; i < keys_.size(); i++) { size_t h = hash(keys_[i]) & mask_; while (slot_[h] != kNone) h = (h + 1) & mask_; slot_[h] = i; }
  }
  std::vector<uint64_t> keys_;
  std::vector<uint32_t> slot_;
  size_t mask_ = 0;
};

// The occupied cubes of a set of points, numbered; every point knows its cube. In two levels: a hash of blocks of 8 x 8 x 8 cubes, few enough
// to stay in the cache, and a table per block. The numbering does not depend on the thread count.
class Cells {
 public:
  // key(i): the cube of point i, kNoKey to leave it out.
  template <class K> Cells(size_t n, int threads, const K& key) : of(n, kNone) {
    const size_t ranges = size_t(std::max(threads, 1)) * 4;
    std::vector<std::vector<uint64_t>> found(ranges);   // the blocks of a range of points, in the order they appear
    parallel_jobs(threads, ranges, [&](size_t r) {
      KeyIndex mine;
      uint64_t last = kNoKey;
      for (size_t i = n * r / ranges; i < n * (r + 1) / ranges; i++) if (const uint64_t k = key(i); k != kNoKey && (k & kBlock) != last) { last = k & kBlock; mine.add(last); }
      found[r] = mine.keys();
    });
    for (const auto& f : found) for (const uint64_t k : f) blocks_.add(k);
    std::vector<uint8_t> used(blocks_.size() * 512);
    parallel_jobs(threads, ranges, [&](size_t r) {
      uint64_t last = kNoKey;
      uint32_t block = 0;
      for (size_t i = n * r / ranges; i < n * (r + 1) / ranges; i++) {
        const uint64_t k = key(i);
        if (k == kNoKey) continue;
        if ((k & kBlock) != last) { last = k & kBlock; block = blocks_.find(last); }
        of[i] = block * 512 + inside(k);
        std::atomic_ref<uint8_t>(used[of[i]]).store(1, std::memory_order_relaxed);
      }
    });
    number_.assign(used.size(), kNone);
    for (size_t c = 0; c < used.size(); c++) if (used[c]) { number_[c] = uint32_t(place_.size()); place_.push_back(uint32_t(c)); }
    parallel_range(threads, n, [&](size_t a, size_t b) { for (size_t i = a; i < b; i++) if (of[i] != kNone) of[i] = number_[of[i]]; });
  }
  size_t size() const { return place_.size(); }
  uint32_t find(uint64_t key) const { const uint32_t b = blocks_.find(key & kBlock); return b == kNone ? kNone : number_[b * 512 + inside(key)]; }
  uint64_t key(uint32_t cell) const { const uint64_t p = place_[cell]; return blocks_.keys()[p / 512] | (p & 7) | ((p >> 3) & 7) << 21 | ((p >> 6) & 7) << 42; }
  std::vector<uint32_t> count() const { std::vector<uint32_t> c(size()); for (const uint32_t i : of) if (i != kNone) c[i]++; return c; }
  std::vector<uint32_t> of;   // point -> cube
 private:
  static constexpr uint64_t kBlock = ~(uint64_t(7) | uint64_t(7) << 21 | uint64_t(7) << 42);
  static uint32_t inside(uint64_t k) { return uint32_t((k & 7) | ((k >> 21) & 7) << 3 | ((k >> 42) & 7) << 6); }
  KeyIndex blocks_;
  std::vector<uint32_t> number_, place_;   // place in the blocks -> cube, and back
};
}  // namespace scanner::mesh
