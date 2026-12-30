/**
 * @file        tests/unit/gpu/frame_mailbox_test.cpp
 *
 * @license     BSD 3-Clause License
 *              See LICENSE file in the project root for full license text.
 */

#include <atomic>
#include <thread>

#include <rex/gpu/frame_mailbox.h>

#include "rex_test.h"

namespace {

using rex::u32;
using rex::u8;
using rex::gpu::FrameImage;
using rex::gpu::FrameMailbox;

FrameImage MakeFrame(u32 width, u32 height, u8 value) {
  return {width, height, std::vector<u8>(static_cast<size_t>(width) * height * 4, value)};
}

}  // namespace

REX_TEST_CASE("A frame mailbox keeps the newest frame and gives it once", "[gpu]") {
  FrameMailbox mailbox;
  FrameImage taken;
  mailbox.Want(true);
  CHECK(!mailbox.Take(taken));

  FrameImage frame = MakeFrame(2, 2, 1);
  CHECK(mailbox.Put(frame));
  frame = MakeFrame(4, 2, 2);
  CHECK(mailbox.Put(frame));
  // The older buffer comes back, so the driver does not make one for each frame.
  CHECK(frame.pixels.size() == 16);

  REQUIRE(mailbox.Take(taken));
  CHECK(taken.width == 4);
  CHECK(taken.height == 2);
  CHECK(taken.pixels == std::vector<u8>(32, 2));
  CHECK(!mailbox.Take(taken));
  CHECK(taken.width == 4);
}

REX_TEST_CASE("A frame mailbox takes no frame that nobody wants", "[gpu]") {
  FrameMailbox mailbox;
  FrameImage taken;
  FrameImage frame = MakeFrame(1, 1, 1);
  CHECK(!mailbox.IsWanted());
  CHECK(!mailbox.Put(frame));
  CHECK(frame.pixels.size() == 4);

  mailbox.Want(true);
  CHECK(mailbox.Put(frame));
  mailbox.Want(false);
  mailbox.Want(true);
  // The frame is from before the second start.
  CHECK(!mailbox.Take(taken));
}

REX_TEST_CASE("A frame mailbox refuses a frame whose size and pixels do not agree", "[gpu]") {
  FrameMailbox mailbox;
  mailbox.Want(true);
  FrameImage empty;
  CHECK(!mailbox.Put(empty));
  FrameImage frame = MakeFrame(2, 2, 1);
  frame.height = 3;
  CHECK(!mailbox.Put(frame));
  CHECK(!mailbox.Take(frame));
}

REX_TEST_CASE("A frame mailbox hands whole frames from one thread to another", "[gpu]") {
  constexpr u32 kFrames = 2000;
  FrameMailbox mailbox;
  mailbox.Want(true);
  std::atomic<bool> done{false};
  std::thread driver([&] {
    FrameImage frame;
    for (u32 i = 0; i < kFrames; ++i) {
      const u32 side = 1 + i % 7;
      frame.width = side;
      frame.height = side;
      frame.pixels.assign(static_cast<size_t>(side) * side * 4, static_cast<u8>(i % 7));
      mailbox.Put(frame);
    }
    done = true;
  });
  bool whole = true;
  bool any = false;
  FrameImage frame;
  for (bool last = false; !last;) {
    last = done;
    while (mailbox.Take(frame)) {
      any = true;
      whole = whole && frame.pixels.size() == static_cast<size_t>(frame.width) * frame.height * 4;
      for (const u8 value : frame.pixels) {
        whole = whole && value == frame.width - 1;
      }
    }
  }
  driver.join();
  CHECK(any);
  CHECK(whole);
}

REX_TEST_CASE("A frame mailbox counts what became of the frames", "[gpu]") {
  FrameMailbox mailbox;
  mailbox.CountFrame();
  mailbox.CountFrame();
  mailbox.CountFrame();
  mailbox.CountIncomplete();
  mailbox.CountFailed();
  const rex::gpu::FrameDeliveryCounts counts = mailbox.GetCounts();
  CHECK(counts.frames == 3);
  CHECK(counts.incomplete == 1);
  CHECK(counts.failed == 1);
  CHECK(counts.stored_pipelines == 0);
  CHECK(counts.stored_pipelines_pending == 0);
}

REX_TEST_CASE("A frame mailbox counts the stored pipelines still to come", "[gpu]") {
  FrameMailbox mailbox;
  mailbox.SetStoredPipelines(3);
  mailbox.CountStoredPipelineDone();
  rex::gpu::FrameDeliveryCounts counts = mailbox.GetCounts();
  CHECK(counts.stored_pipelines == 3);
  CHECK(counts.stored_pipelines_pending == 2);
  // A title that ends before the last one leaves none behind.
  mailbox.SetStoredPipelines(0);
  counts = mailbox.GetCounts();
  CHECK(counts.stored_pipelines == 0);
  CHECK(counts.stored_pipelines_pending == 0);
}
