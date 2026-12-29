/**
 * @file        rex/xam/guide.h
 * @brief       The guide of the console, shown by the host
 *
 * @license     BSD 3-Clause License
 *              See LICENSE file in the project root for full license text.
 */

#pragma once

#include <optional>
#include <string>
#include <vector>

#include <rex/types.h>
#include <rex/utility.h>

namespace rex::xam {

/** A guide page a title can ask for. */
enum class GuidePage : u8 {
  kAchievements,
  kGamerCard, /**< The card of the player with the XUID of the request. */
  kGameInvite,
  kCommunitySessions,
  kParty,
};

struct GuidePageRequest {
  GuidePage page = GuidePage::kAchievements;
  u32 user_index = 0; /**< The user that asked. */
  u64 xuid = 0;       /**< The player the page is about, 0 when the title named none. */
};

/** A message box as the title stated it. */
struct GuideMessageBox {
  u32 id = 0; /**< Names the box in IGuide::AnswerMessageBox. */
  u32 user_index = 0;
  u32 flags = 0;
  u32 focused_button = 0;
  std::string title; /**< Empty when the title passed none. */
  std::string text;
  std::vector<std::string> buttons;
};

struct SigninRequest {
  u32 pane_count = 0; /**< How many users the title wants signed in, as it passed it. */
  u32 flags = 0;
  u32 connected_users = 0; /**< One bit for each user with a pad. */
  /** The lowest user from 1 on with a pad and not signed in, empty when there is none. */
  std::optional<u32> free_user = std::nullopt;
};

/**
 * Shows what a title asks the guide for. For a host that draws its own user interface. The calls
 * come on the guest thread that asked, and none of them may wait for the player.
 */
class IGuideHost {
 public:
  virtual ~IGuideHost() = default;

  /**
   * A title shows a message box and waits. The host answers with IGuide::AnswerMessageBox, from any
   * thread, also from inside this call.
   */
  virtual void OnMessageBox(const GuideMessageBox& box) = 0;

  /**
   * A title asks for a page.
   *
   * @return True when the host shows it, false to answer as without a host.
   */
  virtual bool OnPage(const GuidePageRequest& request) = 0;

  /**
   * A title asks for a sign-in.
   *
   * @return The user from 1 to 3 to sign in to the profile, or empty for nobody.
   */
  virtual std::optional<u32> OnSignin(const SigninRequest& request) = 0;
};

/** The guide of a title. */
class IGuide : public NonCopyable {
 public:
  virtual ~IGuide() = default;

  /**
   * Hands the message boxes, pages and sign-ins of the title to a host. Set it before the title
   * starts, such as in OnTitleLaunch.
   *
   * @param host The host, which must outlive the title, or null for none.
   */
  virtual void SetHost(IGuideHost* host) = 0;

  /**
   * Answers a message box the host was given. The title gets the button and learns that the guide
   * closed. Any thread.
   *
   * @param id The ID of the box.
   * @param button The index of the pressed button, or empty when the player canceled the box.
   * @return False when no such box waits or the box has no such button.
   */
  virtual bool AnswerMessageBox(u32 id, std::optional<u32> button) = 0;
};

}  // namespace rex::xam
