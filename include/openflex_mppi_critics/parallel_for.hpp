// Copyright 2026 OpenFlex contributors
// Licensed under the Apache License, Version 2.0.
//
// Minimal persistent worker pool for scoring MPPI trajectories in parallel.
// Each call splits [0, count) into one contiguous slice per thread; the
// calling thread scores slice 0. Every trajectory is scored independently,
// so results are identical for any thread count. Idle workers sleep on a
// condition variable (no spin-waiting), so the pool costs no CPU between
// control cycles.
#ifndef OPENFLEX_MPPI_CRITICS__PARALLEL_FOR_HPP_
#define OPENFLEX_MPPI_CRITICS__PARALLEL_FOR_HPP_

#include <algorithm>
#include <condition_variable>
#include <cstddef>
#include <exception>
#include <functional>
#include <mutex>
#include <thread>
#include <vector>

namespace openflex_mppi_critics
{
class ParallelFor
{
public:
  using Job = std::function<void(std::size_t begin, std::size_t end, std::size_t slice)>;

  explicit ParallelFor(std::size_t threads = 1)
  {
    resize(threads);
  }

  ~ParallelFor()
  {
    stopWorkers();
  }

  ParallelFor(const ParallelFor &) = delete;
  ParallelFor & operator=(const ParallelFor &) = delete;

  void resize(std::size_t threads)
  {
    threads = std::max<std::size_t>(1, threads);
    if (threads == workers_.size() + 1) {
      return;
    }
    stopWorkers();
    stop_ = false;
    for (std::size_t index = 1; index < threads; ++index) {
      workers_.emplace_back([this, index]() {workerLoop(index);});
    }
  }

  std::size_t threads() const
  {
    return workers_.size() + 1;
  }

  // Run job over [0, count). Blocks until every slice has finished; the first
  // exception thrown by any slice is rethrown here.
  void run(std::size_t count, const Job & job)
  {
    const std::size_t slices = threads();
    if (slices == 1 || count < 2 * slices) {
      job(0, count, 0);
      return;
    }
    {
      std::lock_guard<std::mutex> lock(mutex_);
      job_ = &job;
      count_ = count;
      slices_ = slices;
      remaining_ = slices - 1;
      error_ = nullptr;
      ++generation_;
    }
    start_.notify_all();
    std::exception_ptr local_error;
    try {
      job(0, sliceEnd(0, count, slices), 0);
    } catch (...) {
      local_error = std::current_exception();
    }
    std::unique_lock<std::mutex> lock(mutex_);
    done_.wait(lock, [this]() {return remaining_ == 0;});
    job_ = nullptr;
    if (local_error) {
      std::rethrow_exception(local_error);
    }
    if (error_) {
      std::rethrow_exception(error_);
    }
  }

  static std::size_t sliceBegin(std::size_t slice, std::size_t count, std::size_t slices)
  {
    return slice * count / slices;
  }

  static std::size_t sliceEnd(std::size_t slice, std::size_t count, std::size_t slices)
  {
    return (slice + 1) * count / slices;
  }

private:
  void workerLoop(std::size_t index)
  {
    std::size_t seen = 0;
    for (;;) {
      const Job * job = nullptr;
      std::size_t count = 0;
      std::size_t slices = 1;
      {
        std::unique_lock<std::mutex> lock(mutex_);
        start_.wait(lock, [&]() {return stop_ || generation_ != seen;});
        if (stop_) {
          return;
        }
        seen = generation_;
        job = job_;
        count = count_;
        slices = slices_;
      }
      std::exception_ptr error;
      try {
        (*job)(sliceBegin(index, count, slices), sliceEnd(index, count, slices), index);
      } catch (...) {
        error = std::current_exception();
      }
      {
        std::lock_guard<std::mutex> lock(mutex_);
        if (error && !error_) {
          error_ = error;
        }
        if (--remaining_ == 0) {
          done_.notify_one();
        }
      }
    }
  }

  void stopWorkers()
  {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      stop_ = true;
    }
    start_.notify_all();
    for (auto & worker : workers_) {
      if (worker.joinable()) {
        worker.join();
      }
    }
    workers_.clear();
  }

  std::vector<std::thread> workers_;
  std::mutex mutex_;
  std::condition_variable start_, done_;
  const Job * job_{nullptr};
  std::size_t count_{0};
  std::size_t slices_{1};
  std::size_t remaining_{0};
  std::size_t generation_{0};
  std::exception_ptr error_;
  bool stop_{false};
};
}  // namespace openflex_mppi_critics

#endif  // OPENFLEX_MPPI_CRITICS__PARALLEL_FOR_HPP_
