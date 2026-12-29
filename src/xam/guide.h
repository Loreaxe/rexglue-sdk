/**
 * @file        xam/guide.h
 *
 * @license     BSD 3-Clause License
 *              See LICENSE file in the project root for full license text.
 */

#pragma once

#include <atomic>
#include <memory>
#include <mutex>
#include <optional>
#include <vector>

#include <rex/kernel/types/status.h>
#include <rex/xam/guide.h>

#include "xam/xam_title.h"

namespace rex::xam {

/** Hands the guide calls of a title to the host and keeps the message boxes that wait. */
class Guide final : public IGuide {
 public:
  /**
   * @param title The kernel interfaces of the title. They outlive this object.
   * @param shown The count of dialogs on screen. It outlives this object.
   */
  Guide(const XAMTitle& title, std::atomic<int>& shown);

  void SetHost(IGuideHost* host) override;
  bool AnswerMessageBox(u32 id, std::optional<u32> button) override;

  /** Returns the host, null when there is none. */
  IGuideHost* GetHost() const { return host_.load(std::memory_order_acquire); }

  /**
   * Gives a message box to the host, which must exist. The calling guest thread waits for the
   * answer when the title passed no overlapped block.
   *
   * @param box The box. Its ID is set here.
   * @param result_ptr Guest address the index of the pressed button is written to.
   * @param overlapped Guest address of the XOVERLAPPED, 0 for none.
   */
  kernel::X_RESULT ShowMessageBox(GuideMessageBox box, u32 result_ptr, u32 overlapped);

  /**
   * Asks the host to show a page.
   *
   * @return False when there is no host or it does not show the page.
   */
  bool ShowPage(const GuidePageRequest& request);

 private:
  struct WaitingBox;

  std::shared_ptr<WaitingBox> Take(u32 id, std::optional<u32> button);
  void CloseUI();

  const XAMTitle& title_;
  std::atomic<int>& shown_;
  std::atomic<IGuideHost*> host_{nullptr};
  std::mutex mutex_;
  std::vector<std::shared_ptr<WaitingBox>> waiting_;
  u32 next_id_ = 1;
};

}  // namespace rex::xam
