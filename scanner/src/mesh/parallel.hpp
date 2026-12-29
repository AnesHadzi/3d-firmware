#pragma once
#include <algorithm>
#include <atomic>
#include <cstddef>
#include <exception>
#include <mutex>
#include <thread>
#include <vector>
namespace scanner::mesh {
// f(job) for every job 0..jobs-1 on `threads` threads, the next free one takes the next job. The first exception is thrown again here.
template <class F> void parallel_jobs(int threads, size_t jobs, const F& f) {
  const size_t t = std::min<size_t>(size_t(std::max(threads, 1)), jobs);
  if (t <= 1) { for (size_t j = 0; j < jobs; j++) f(j); return; }
  std::atomic<size_t> next{0};
  std::exception_ptr error;
  std::mutex m;
  const auto work = [&] {
    try {
      for (size_t j; (j = next++) < jobs;) f(j);
    } catch (...) {
      const std::lock_guard<std::mutex> l(m);
      if (!error) error = std::current_exception();
      next = jobs;
    }
  };
  std::vector<std::thread> pool;
  for (size_t k = 1; k < t; k++) pool.emplace_back(work);
  work();
  for (auto& th : pool) th.join();
  if (error) std::rethrow_exception(error);
}
// f(begin, end) over 0..n in pieces.
template <class F> void parallel_range(int threads, size_t n, const F& f) {
  const size_t pieces = threads <= 1 ? 1 : std::min<size_t>(size_t(threads) * 4, n / 1024 + 1);
  parallel_jobs(threads, pieces, [&](size_t p) { f(n * p / pieces, n * (p + 1) / pieces); });
}
}  // namespace scanner::mesh
