/**
 * @file        xam/guide.cpp
 *
 * @license     BSD 3-Clause License
 *              See LICENSE file in the project root for full license text.
 */

#include "xam/guide.h"

#include <algorithm>
#include <chrono>
#include <utility>

#include <rex/logging/log_category.h>
#include <rex/memory.h>
#include <rex/platform/sync.h>
#include <rex/platform/thread.h>

#include "xam/categories.h"

namespace rex::xam {

namespace {

// XN_SYS_UI, 1 when the guide opens and 0 when it closed.
constexpr kernel::XNotificationID kSystemUI = 0x00000009;

// Some titles create their listener only after the overlapped block completed.
constexpr std::chrono::milliseconds kCloseDelay{100};

}  // namespace

struct Guide::WaitingBox {
  u32 id = 0;
  u32 button_count = 0;
  u32 result_ptr = 0;
  u32 overlapped = 0;
  kernel::X_RESULT result = kernel::X_ERROR_CANCELLED;
  std::unique_ptr<rex::platform::Event> answered =
      rex::platform::Event::CreateManualResetEvent(false);
};

Guide::Guide(const XAMTitle& title, std::atomic<int>& shown) : title_(title), shown_(shown) {}

void Guide::SetHost(IGuideHost* host) {
  host_.store(host, std::memory_order_release);
}

void Guide::CloseUI() {
  --shown_;
  title_.notifier.BroadcastNotification(kSystemUI, 0);
}

kernel::X_RESULT Guide::ShowMessageBox(GuideMessageBox box, u32 result_ptr, u32 overlapped) {
  auto waiting = std::make_shared<WaitingBox>();
  waiting->button_count = static_cast<u32>(box.buttons.size());
  waiting->result_ptr = result_ptr;
  waiting->overlapped = overlapped;

  // The answer completes the block, so it is pending before the host sees the box.
  if (overlapped) {
    title_.overlapped_dispatcher.MarkPending(overlapped);
  }
  ++shown_;
  title_.notifier.BroadcastNotification(kSystemUI, 1);
  {
    std::lock_guard lock(mutex_);
    waiting->id = next_id_++;
    waiting_.push_back(waiting);
  }
  box.id = waiting->id;
  REXXAM_INFO("message box {} for user {}, '{}', {} buttons, focus {}, flags {:08X}{}", box.id,
              box.user_index, box.title, box.buttons.size(), box.focused_button, box.flags,
              overlapped ? "" : ", the caller waits");
  GetHost()->OnMessageBox(box);
  if (overlapped) {
    return kernel::X_ERROR_IO_PENDING;
  }

  // The wait throws when the thread must stop. The box goes with it.
  auto forget = rex::ScopeGuard([this, id = waiting->id] {
    std::lock_guard lock(mutex_);
    if (std::erase_if(waiting_, [id](const auto& entry) { return entry->id == id; }) != 0) {
      --shown_;
    }
  });
  title_.threads.GetObjectWaiter().WaitHostObject(waiting->answered.get(),
                                                  std::chrono::milliseconds::max());
  title_.threads.SleepCurrentThread(kCloseDelay);
  CloseUI();
  return waiting->result;
}

std::shared_ptr<Guide::WaitingBox> Guide::Take(u32 id, std::optional<u32> button) {
  std::lock_guard lock(mutex_);
  const auto found =
      std::ranges::find_if(waiting_, [id](const auto& entry) { return entry->id == id; });
  if (found == waiting_.end() || (button && *button >= (*found)->button_count)) {
    return nullptr;
  }
  auto box = *found;
  waiting_.erase(found);
  return box;
}

bool Guide::AnswerMessageBox(u32 id, std::optional<u32> button) {
  const std::shared_ptr<WaitingBox> box = Take(id, button);
  if (!box) {
    return false;
  }
  if (button) {
    REXXAM_INFO("message box {} answered with button {}", id, *button);
    if (box->result_ptr) {
      rex::memory::store_and_swap<u32>(title_.membase.TranslateVirtual(box->result_ptr), *button);
    }
    box->result = kernel::X_ERROR_SUCCESS;
  } else {
    REXXAM_INFO("message box {} canceled", id);
  }
  if (!box->overlapped) {
    box->answered->Set();
    return true;
  }
  title_.overlapped_dispatcher.Post([this, box] {
    title_.overlapped_dispatcher.CompletePending(box->overlapped, {.result = box->result});
    rex::platform::SleepFor(kCloseDelay);
    CloseUI();
  });
  return true;
}

bool Guide::ShowPage(const GuidePageRequest& request) {
  IGuideHost* host = GetHost();
  if (!host) {
    return false;
  }
  REXXAM_INFO("guide page {} asked for by user {}, player {:016X}", static_cast<u32>(request.page),
              request.user_index, request.xuid);
  return host->OnPage(request);
}

}  // namespace rex::xam
