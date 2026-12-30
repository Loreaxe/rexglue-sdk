/**
 * @file        gpu/xenos/async_pipeline_creation.h
 * @brief       Ownership of a pipeline queued for asynchronous creation.
 *
 * @copyright   Copyright (c) 2026 Rien Gupta <rgupta9@scu.edu>
 *              All rights reserved.
 *
 * @license     BSD 3-Clause License
 *              See LICENSE file in the project root for full license text.
 */
#pragma once

#include <atomic>
#include <condition_variable>
#include <cstddef>
#include <mutex>

#include <rex/types.h>

namespace rex::gpu {

/**
 * Who creates a pipeline queued for a creation thread. A draw that cannot be skipped claims a
 * queued pipeline and creates it itself; a creation thread that pops a claimed pipeline drops
 * it. Exactly one side creates it.
 */
class AsyncPipelineCreation {
 public:
  enum class State : u8 {
    /** Created, failed, or never queued. */
    kDone,
    kQueued,
    kWorker,
    kDrawThread,
  };

  AsyncPipelineCreation() = default;
  AsyncPipelineCreation(const AsyncPipelineCreation& other) : state_(other.GetState()) {}
  AsyncPipelineCreation& operator=(const AsyncPipelineCreation& other) {
    state_.store(other.GetState(), std::memory_order_release);
    return *this;
  }

  State GetState() const { return state_.load(std::memory_order_acquire); }
  bool IsPending() const { return GetState() != State::kDone; }

  /** Before the pipeline is pushed to the creation queue. */
  void MarkQueued() { state_.store(State::kQueued, std::memory_order_release); }
  /** A creation thread popped the pipeline. False when a draw already claimed it. */
  bool TakeForWorker() { return Take(State::kWorker); }
  /** A draw needs the pipeline now. False when a creation thread has it or it is done. */
  bool ClaimForDrawThread() { return Take(State::kDrawThread); }
  /** After the result (pipeline or failure) is stored. Hold the lock waiters use. */
  void MarkDone() { state_.store(State::kDone, std::memory_order_release); }

 private:
  bool Take(State owner) {
    State expected = State::kQueued;
    return state_.compare_exchange_strong(expected, owner, std::memory_order_acq_rel);
  }

  std::atomic<State> state_{State::kDone};
};

/** Marks creation done under the lock and wakes the threads waiting on the condition. */
inline void FinishAsyncPipelineCreation(AsyncPipelineCreation& creation, std::mutex& lock,
                                        std::condition_variable& done) {
  {
    std::lock_guard<std::mutex> guard(lock);
    creation.MarkDone();
  }
  done.notify_all();
}

/**
 * Makes a pending pipeline ready for a draw that cannot be skipped: creates it on this thread if
 * still queued, otherwise waits for the creation thread that has it.
 *
 * @param create Stores the pipeline or its failure; called at most once.
 * @return Whether the pipeline was pending.
 */
template <typename Create>
bool AwaitAsyncPipelineForDraw(AsyncPipelineCreation& creation, std::mutex& lock,
                               std::condition_variable& done, Create&& create) {
  if (!creation.IsPending()) {
    return false;
  }
  if (creation.ClaimForDrawThread()) {
    create();
    FinishAsyncPipelineCreation(creation, lock, done);
    return true;
  }
  std::unique_lock<std::mutex> guard(lock);
  done.wait(guard, [&creation]() { return !creation.IsPending(); });
  return true;
}

/**
 * Whether a draw makes its pending pipeline ready now instead of being skipped until it is. A
 * pipeline the title only now asks for may be skipped where the draw allows it. One from the
 * storage is not: the whole load is still to come when the title starts to draw, and pictures would
 * be held back until its end.
 */
constexpr bool DoesDrawAwaitPipeline(bool async_allowed, bool from_storage) {
  return !async_allowed || from_storage;
}

/** Counts the stored pipelines that are created while the title already runs. */
class StoredPipelineLoad {
 public:
  struct Totals {
    size_t requested;
    size_t created;
  };

  /** Before the first of them is queued. */
  void Begin(size_t count) {
    requested_ = count;
    created_.store(0, std::memory_order_relaxed);
    pending_.store(count, std::memory_order_release);
  }
  /**
   * One of them was created or failed. Any thread, once for each.
   *
   * @return True for the last one, whose caller then sees the totals of all.
   */
  bool Finish(bool created) {
    if (created) {
      created_.fetch_add(1, std::memory_order_relaxed);
    }
    return pending_.fetch_sub(1, std::memory_order_acq_rel) == 1;
  }
  size_t GetPending() const { return pending_.load(std::memory_order_acquire); }
  Totals GetTotals() const { return {requested_, created_.load(std::memory_order_relaxed)}; }

 private:
  size_t requested_ = 0;
  std::atomic<size_t> created_{0};
  std::atomic<size_t> pending_{0};
};

}  // namespace rex::gpu
