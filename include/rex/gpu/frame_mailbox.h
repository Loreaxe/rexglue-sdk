/**
 * @file        rex/gpu/frame_mailbox.h
 * @brief       Finished title frames on their way from the graphics driver to a host.
 *
 * @license     BSD 3-Clause License
 *              See LICENSE file in the project root for full license text.
 */

#pragma once

#include <atomic>
#include <mutex>
#include <utility>

#include <rex/gpu/frame_image.h>
#include <rex/types.h>

namespace rex::gpu {

/** What became of the frames the title ended. The counts wrap, so compare two readings. */
struct FrameDeliveryCounts {
  u32 frames = 0;     /**< Frames the title ended. */
  u32 incomplete = 0; /**< Of these, held back because a pipeline of a draw is not ready. */
  u32 failed = 0;     /**< Of these, finished and wanted, but not copied to host memory. */
  /** Pipelines of earlier sessions the driver creates at the start of this one. Does not wrap. */
  u32 stored_pipelines = 0;
  /** Of these, not created yet. A draw that needs one waits, and no frame ends meanwhile. */
  u32 stored_pipelines_pending = 0;
};

/**
 * Holds the newest finished frame in host memory until a host takes it.
 *
 * The driver puts on its own thread, and the host takes on one thread. The lock is held only while
 * two images change places. A frame that is not wanted costs the driver one load.
 */
class FrameMailbox {
 public:
  bool IsWanted() const { return wanted_.load(std::memory_order_relaxed); }

  /**
   * Starts or stops the delivery. Stopping drops a frame not taken, so a later start never gives a
   * frame from before it. Any thread.
   *
   * @param wanted True to have the driver put its frames.
   */
  void Want(bool wanted) {
    std::lock_guard lock(mutex_);
    wanted_.store(wanted, std::memory_order_relaxed);
    if (!wanted) {
      fresh_ = false;
    }
  }

  /**
   * Leaves an image as the newest frame.
   *
   * @param image The frame. It holds another buffer afterwards, for the next one.
   * @return False when the frame is not wanted, or its size and its pixels do not agree.
   */
  bool Put(FrameImage& image) {
    if (image.width == 0 || image.height == 0 ||
        image.pixels.size() != static_cast<size_t>(image.width) * image.height * 4) {
      return false;
    }
    std::lock_guard lock(mutex_);
    if (!IsWanted()) {
      return false;
    }
    std::swap(newest_, image);
    fresh_ = true;
    return true;
  }

  /**
   * Takes the newest frame, once.
   *
   * @param image Receives the frame. Its buffer goes back for a later one.
   * @return False when there is no frame that was not taken yet, and the image is unchanged.
   */
  bool Take(FrameImage& image) {
    std::lock_guard lock(mutex_);
    if (!fresh_) {
      return false;
    }
    std::swap(newest_, image);
    fresh_ = false;
    return true;
  }

  void CountFrame() { frames_.fetch_add(1, std::memory_order_relaxed); }
  void CountIncomplete() { incomplete_.fetch_add(1, std::memory_order_relaxed); }
  void CountFailed() { failed_.fetch_add(1, std::memory_order_relaxed); }

  /** States how many stored pipelines are about to be created, before the first of them is. */
  void SetStoredPipelines(u32 count) {
    stored_pipelines_.store(count, std::memory_order_relaxed);
    stored_pipelines_pending_.store(count, std::memory_order_relaxed);
  }
  /** One of them was created, or failed. Any thread, once for each. */
  void CountStoredPipelineDone() {
    stored_pipelines_pending_.fetch_sub(1, std::memory_order_relaxed);
  }

  FrameDeliveryCounts GetCounts() const {
    return {frames_.load(std::memory_order_relaxed), incomplete_.load(std::memory_order_relaxed),
            failed_.load(std::memory_order_relaxed),
            stored_pipelines_.load(std::memory_order_relaxed),
            stored_pipelines_pending_.load(std::memory_order_relaxed)};
  }

 private:
  std::atomic<bool> wanted_{false};
  std::atomic<u32> frames_{0};
  std::atomic<u32> incomplete_{0};
  std::atomic<u32> failed_{0};
  std::atomic<u32> stored_pipelines_{0};
  std::atomic<u32> stored_pipelines_pending_{0};
  std::mutex mutex_;
  bool fresh_ = false;
  FrameImage newest_;
};

}  // namespace rex::gpu
