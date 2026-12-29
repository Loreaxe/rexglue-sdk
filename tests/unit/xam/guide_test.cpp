/**
 * @file        tests/unit/xam/guide_test.cpp
 *
 * @license     BSD 3-Clause License
 *              See LICENSE file in the project root for full license text.
 */

#include "rex_test.h"

#include <chrono>
#include <optional>
#include <string>
#include <string_view>
#include <thread>
#include <utility>
#include <vector>

#include <rex/kernel/heap.h>
#include <rex/kernel/title_runtime.h>
#include <rex/kernel/types/io.h>
#include <rex/string/text.h>
#include <rex/xam/guide.h>
#include <rex/xam/local_users.h>

#include "kernel/kernel_fixture.h"
#include "kernel/title_state.h"

using namespace rex::kernel;
using rex::test::Caller;
using rex::test::KernelFixture;
using rex::xam::GuidePage;

namespace {

constexpr rex::u32 kIOPending = 0x3E5;
constexpr rex::u32 kCancelled = 0x4C7;
constexpr rex::u32 kNoSuchUser = 0x525;
constexpr rex::u32 kSystemUI = 0x9;
constexpr rex::u32 kSigninChanged = 0xA;

/** Keeps what the title asked for. It answers a box at once when it has an answer ready. */
class TestHost final : public rex::xam::IGuideHost {
 public:
  explicit TestHost(rex::xam::IGuide& guide) : guide_(guide) { guide_.SetHost(this); }
  ~TestHost() override { guide_.SetHost(nullptr); }

  void OnMessageBox(const rex::xam::GuideMessageBox& box) override {
    boxes.push_back(box);
    if (answer) {
      guide_.AnswerMessageBox(box.id, *answer);
    }
  }

  bool OnPage(const rex::xam::GuidePageRequest& request) override {
    pages.push_back(request);
    return shows_pages;
  }

  std::optional<rex::u32> OnSignin(const rex::xam::SigninRequest& request) override {
    signins.push_back(request);
    return signin;
  }

  std::vector<rex::xam::GuideMessageBox> boxes;
  std::vector<rex::xam::GuidePageRequest> pages;
  std::vector<rex::xam::SigninRequest> signins;
  std::optional<std::optional<rex::u32>> answer;
  std::optional<rex::u32> signin;
  bool shows_pages = true;

 private:
  rex::xam::IGuide& guide_;
};

rex::u32 PutWide(Caller& c, std::u16string_view text) {
  const rex::u32 address = c.Alloc(static_cast<rex::u32>((text.size() + 1) * sizeof(char16_t)));
  rex::string::CopyAndSwapTruncating(
      StateOf(c.GetRuntime()).GetAddressSpace()->TranslateVirtual<char16_t*>(address), text,
      text.size() + 1);
  return address;
}

rex::u32 ShowBox(Caller& c, rex::u32 user, rex::u32 result_ptr, rex::u32 overlapped) {
  const rex::u32 buttons = c.Alloc(8);
  c.Store32(buttons, PutWide(c, u"No"));
  c.Store32(buttons + 4, PutWide(c, u"Yes"));
  return c.XAM("XamShowMessageBoxUI", {user, PutWide(c, u"Pick"), PutWide(c, u"Body"), 2, buttons,
                                       1, 2, result_ptr, overlapped});
}

rex::u32 OverlappedResult(Caller& c, rex::u32 overlapped) {
  return XOverlappedGetResult(
      StateOf(c.GetRuntime()).GetAddressSpace()->TranslateVirtual<XOVERLAPPED*>(overlapped));
}

rex::u32 WaitOverlapped(Caller& c, rex::u32 overlapped) {
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);
  while (OverlappedResult(c, overlapped) == kIOPending &&
         std::chrono::steady_clock::now() < deadline) {
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  return OverlappedResult(c, overlapped);
}

/** Reads the notifications of a title in order. */
class Listener {
 public:
  explicit Listener(Caller& c)
      : c_(c),
        handle_(c.XAM("XamNotifyCreateListener", {~0ull, 0})),
        id_ptr_(c.Alloc(4)),
        value_ptr_(c.Alloc(4)) {
    while (Take()) {}
  }

  std::optional<std::pair<rex::u32, rex::u32>> Take() {
    if (c_.XAM("XNotifyGetNext", {handle_, 0, id_ptr_, value_ptr_}) != 1) {
      return std::nullopt;
    }
    return std::pair{c_.Load32(id_ptr_), c_.Load32(value_ptr_)};
  }

  std::pair<rex::u32, rex::u32> Wait() {
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);
    while (std::chrono::steady_clock::now() < deadline) {
      if (auto taken = Take()) {
        return *taken;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    return {0, 0};
  }

 private:
  Caller& c_;
  rex::u32 handle_;
  rex::u32 id_ptr_;
  rex::u32 value_ptr_;
};

using Notification = std::pair<rex::u32, rex::u32>;

}  // namespace

REX_TEST_CASE("guide: the host answers a message box", "[xam][guide]") {
  KernelFixture fixture;
  TestHost host(fixture.GetRuntime().GetGuide());
  fixture.RunOnGuestThread([&](Caller& c) {
    Listener listener(c);
    const rex::u32 result_ptr = c.Alloc(4);
    const rex::u32 overlapped = c.Alloc(0x1C);
    c.Store32(result_ptr, 0xDEADBEEF);
    CHECK(ShowBox(c, 2, result_ptr, overlapped) == kIOPending);
    REQUIRE(host.boxes.size() == 1);
    const rex::xam::GuideMessageBox& box = host.boxes.front();
    CHECK(box.user_index == 2);
    CHECK(box.flags == 2);
    CHECK(box.focused_button == 1);
    CHECK(box.title == "Pick");
    CHECK(box.text == "Body");
    CHECK(box.buttons == std::vector<std::string>{"No", "Yes"});
    CHECK(listener.Wait() == Notification{kSystemUI, 1});
    CHECK(OverlappedResult(c, overlapped) == kIOPending);
    CHECK(c.XAM("XamIsUIActive") == 1);

    rex::xam::IGuide& guide = c.GetRuntime().GetGuide();
    CHECK_FALSE(guide.AnswerMessageBox(box.id + 1, 0));
    CHECK_FALSE(guide.AnswerMessageBox(box.id, 2));
    CHECK(guide.AnswerMessageBox(box.id, 0));
    CHECK_FALSE(guide.AnswerMessageBox(box.id, 0));
    CHECK(WaitOverlapped(c, overlapped) == 0);
    CHECK(c.Load32(result_ptr) == 0);
    CHECK(listener.Wait() == Notification{kSystemUI, 0});
    CHECK(c.XAM("XamIsUIActive") == 0);
  });
}

REX_TEST_CASE("guide: a canceled message box leaves the button alone", "[xam][guide]") {
  KernelFixture fixture;
  TestHost host(fixture.GetRuntime().GetGuide());
  fixture.RunOnGuestThread([&](Caller& c) {
    const rex::u32 result_ptr = c.Alloc(4);
    const rex::u32 overlapped = c.Alloc(0x1C);
    c.Store32(result_ptr, 0xDEADBEEF);
    CHECK(ShowBox(c, 0, result_ptr, overlapped) == kIOPending);
    REQUIRE(host.boxes.size() == 1);
    CHECK(c.GetRuntime().GetGuide().AnswerMessageBox(host.boxes.front().id, std::nullopt));
    CHECK(WaitOverlapped(c, overlapped) == kCancelled);
    CHECK(c.Load32(result_ptr) == 0xDEADBEEF);
  });
}

REX_TEST_CASE("guide: a caller without an overlapped block waits for the answer", "[xam][guide]") {
  KernelFixture fixture;
  TestHost host(fixture.GetRuntime().GetGuide());
  host.answer = std::optional<rex::u32>(1);
  fixture.RunOnGuestThread([&](Caller& c) {
    const rex::u32 result_ptr = c.Alloc(4);
    CHECK(ShowBox(c, 0, result_ptr, 0) == 0);
    CHECK(c.Load32(result_ptr) == 1);
    host.answer = std::optional<rex::u32>();
    CHECK(ShowBox(c, 0, result_ptr, 0) == kCancelled);
  });
}

REX_TEST_CASE("guide: pages go to the host", "[xam][guide]") {
  KernelFixture fixture;
  TestHost host(fixture.GetRuntime().GetGuide());
  fixture.RunOnGuestThread([&](Caller& c) {
    CHECK(c.XAM("XamShowGamerCardUIForXUID", {1, 0x0009000012345678ull}) == 0);
    CHECK(c.XAM("XamShowAchievementsUI", {0}) == 0);
    CHECK(c.XAM("XamShowGameInviteUI", {0, 0, 0, 0}) == 0);
    CHECK(c.XAM("XamShowCommunitySessionsUI", {0, 1}) == 0);
    CHECK(c.XAM("XamShowPartyUI", {0, 0}) == 0);
    REQUIRE(host.pages.size() == 5);
    CHECK(host.pages[0].page == GuidePage::kGamerCard);
    CHECK(host.pages[0].user_index == 1);
    CHECK(host.pages[0].xuid == 0x0009000012345678ull);
    CHECK(host.pages[1].page == GuidePage::kAchievements);
    CHECK(host.pages[2].page == GuidePage::kGameInvite);
    CHECK(host.pages[3].page == GuidePage::kCommunitySessions);
    CHECK(host.pages[4].page == GuidePage::kParty);
    host.shows_pages = false;
    CHECK(c.XAM("XamShowPartyUI", {0, 0}) != 0);
  });
}

REX_TEST_CASE("local users: a second user signs in to the one profile", "[xam][local_users]") {
  KernelFixture fixture;
  TestHost host(fixture.GetRuntime().GetGuide());
  host.signin = 2;
  fixture.RunOnGuestThread([&](Caller& c) {
    rex::xam::ILocalUsers& users = c.GetRuntime().GetLocalUsers();
    Listener listener(c);
    const rex::u32 name = c.Alloc(16);
    CHECK(c.XAM("XamUserGetSigninState", {0}) == 1);
    CHECK(c.XAM("XamUserGetSigninState", {2}) == 0);
    CHECK(c.XAM("XamUserGetName", {2, name, 16}) != 0);

    CHECK(c.XAM("XamShowSigninUI", {2, 0}) == 0);
    REQUIRE(host.signins.size() == 1);
    CHECK(host.signins.front().pane_count == 2);
    CHECK(listener.Wait() == Notification{kSystemUI, 1});
    CHECK_FALSE(listener.Take().has_value());
    CHECK(listener.Wait() == Notification{kSigninChanged, 1});
    CHECK(listener.Wait() == Notification{kSystemUI, 0});

    CHECK(c.XAM("XamUserGetSigninState", {2}) == 1);
    CHECK(c.XAM("XamUserGetSigninState", {1}) == 0);
    CHECK(c.XAM("XamUserGetName", {2, name, 16}) == 0);
    CHECK(users.GetXUID(2) == (users.GetXUID(0) ^ 2));
    CHECK(users.GetXUID(1) == 0);
    CHECK(users.FindUser(users.GetXUID(2)) == 2);
    CHECK_FALSE(users.FindUser(users.GetXUID(0) ^ 1).has_value());

    CHECK(users.SignOut(2));
    CHECK_FALSE(users.SignOut(2));
    CHECK(listener.Wait() == Notification{kSigninChanged, 1});
    CHECK(c.XAM("XamUserGetSigninState", {2}) == 0);
  });
}

REX_TEST_CASE("local users: user 0 stays and the online sign-in can move", "[xam][local_users]") {
  KernelFixture fixture;
  fixture.RunOnGuestThread([&](Caller& c) {
    rex::xam::ILocalUsers& users = c.GetRuntime().GetLocalUsers();
    CHECK_FALSE(users.SignOut(0));
    CHECK_FALSE(users.SignIn(0));
    CHECK_FALSE(users.SignIn(4));
    CHECK(users.IsSignedIn(0));
    CHECK_FALSE(users.IsSignedIn(4));
    Listener listener(c);
    CHECK(users.GetOnlineUser() == 0);
    CHECK_FALSE(users.SetOnlineUser(0));
    CHECK_FALSE(users.SetOnlineUser(4));
    CHECK(users.SetOnlineUser(1));
    CHECK(listener.Wait() == Notification{kSigninChanged, 1});
    CHECK(users.GetOnlineUser() == 1);
    const rex::u32 value = c.Alloc(4);
    CHECK(c.XAM("XamUserCheckPrivilege", {3, 0xFE, value}) == kNoSuchUser);
    CHECK(c.XAM("XamUserCheckPrivilege", {0, 0xFE, value}) == 0);
    CHECK(c.Load32(value) == 0);
  });
}
