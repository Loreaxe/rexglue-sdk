/**
 * @file        tests/unit/gpu/null_command_processor_test.cpp
 *
 * @copyright   Copyright (c) 2026 Tom Clay <tomc@tctechstuff.com>
 *              All rights reserved.
 *
 * @license     BSD 3-Clause License
 *              See LICENSE file in the project root for full license text.
 */

#include "rex_test.h"

#include <chrono>
#include <memory>
#include <string_view>
#include <thread>

#include "fake_driver_context.h"
#include "fake_title_context.h"
#include "gpu/xenos/command_processor.h"
#include "gpu/xenos/null/null_xenos_graphics_driver.h"
#include "gpu/xenos/xenos_graphics_driver_base.h"
#include "test_memory.h"

namespace {

/** A command processor whose context does not come up. */
class BrokenCommandProcessor final : public rex::gpu::CommandProcessor {
 public:
  BrokenCommandProcessor(rex::gpu::XenosGraphicsDriverBase* driver, const rex::TitleInfo& info,
                         rex::IPhysicalMemory& memory, rex::IPhysicalWriteWatch& watch,
                         rex::IGuestInterrupts& interrupts, int& shutdowns)
      : CommandProcessor(driver, info, memory, watch, interrupts), shutdowns_(shutdowns) {}

  void IssueSwap(rex::u32, rex::u32, rex::u32) override {}

 protected:
  bool SetupContext() override { return false; }
  void ShutdownContext() override { ++shutdowns_; }
  rex::gpu::Shader* LoadShader(rex::xenos::ShaderType, rex::u32, const rex::u32*,
                               rex::u32) override {
    return nullptr;
  }
  bool IssueDraw(rex::xenos::PrimitiveType, rex::u32, IndexBuffer*, bool) override { return true; }
  bool IssueCopy() override { return true; }

 private:
  int& shutdowns_;
};

/** A driver without a host GPU, or with one whose command processor does not start. */
class BrokenDriver final : public rex::gpu::XenosGraphicsDriverBase {
 public:
  explicit BrokenDriver(bool has_provider) : has_provider_(has_provider) {}

  std::string_view GetName() const override { return "broken"; }

  int processors = 0;
  int context_shutdowns = 0;

 protected:
  bool CreateProvider(bool) override { return has_provider_; }
  std::unique_ptr<rex::gpu::CommandProcessor> CreateCommandProcessor() override {
    ++processors;
    return std::make_unique<BrokenCommandProcessor>(
        this, title_info_, *physical_memory_, *write_watch_, *guest_interrupts_, context_shutdowns);
  }

 private:
  bool has_provider_;
};

struct Fixture {
  Fixture() { rex::test::ReleaseTestMemory(); }
  ~Fixture() { rex::test::ReleaseTestMemory(); }
};

}  // namespace

REX_TEST_CASE_METHOD(Fixture, "Shutdown stops vblanks before the command processor goes away",
                     "[gpu]") {
  for (rex::u32 cycle = 0; cycle < 10; ++cycle) {
    rex::test::FakeTitleContext title(rex::test::GetTestMemory());
    rex::test::FakeDriverContext context;
    rex::gpu::null::NullXenosGraphicsDriver driver;
    REQUIRE(driver.Initialize(context));
    REQUIRE(driver.AttachTitle(rex::TitleInfo{}, title, title, title));
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
    driver.DetachTitle();
    driver.Shutdown();
  }
}

REX_TEST_CASE_METHOD(Fixture, "The command processor shuts down promptly while it waits idle",
                     "[gpu]") {
  constexpr auto kIdleTime = std::chrono::milliseconds(200);
  constexpr auto kShutdownBound = std::chrono::seconds(2);

  rex::test::FakeTitleContext title(rex::test::GetTestMemory());
  rex::test::FakeDriverContext context;
  rex::gpu::null::NullXenosGraphicsDriver driver;
  REQUIRE(driver.Initialize(context));
  REQUIRE(driver.AttachTitle(rex::TitleInfo{}, title, title, title));

  std::this_thread::sleep_for(kIdleTime);
  const auto start = std::chrono::steady_clock::now();
  driver.DetachTitle();
  CHECK(std::chrono::steady_clock::now() - start < kShutdownBound);
  driver.Shutdown();
}

REX_TEST_CASE_METHOD(Fixture, "Enabling the read pointer write back stores the read pointer",
                     "[gpu]") {
  constexpr rex::u32 kWriteBackAddress = 0x100;
  constexpr auto kStoreBound = std::chrono::seconds(2);

  rex::test::FakeTitleContext title(rex::test::GetTestMemory());
  rex::test::FakeDriverContext context;
  rex::gpu::null::NullXenosGraphicsDriver driver;
  REQUIRE(driver.Initialize(context));
  REQUIRE(driver.AttachTitle(rex::TitleInfo{}, title, title, title));

  driver.EnableReadPointerWriteBack(kWriteBackAddress, 6);

  const auto start = std::chrono::steady_clock::now();
  bool stored = false;
  while (!stored && std::chrono::steady_clock::now() - start < kStoreBound) {
    for (const auto& store : title.GetStores()) {
      stored = stored || store.address == kWriteBackAddress;
    }
    if (!stored) {
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
  }
  CHECK(stored);
  driver.DetachTitle();
  driver.Shutdown();
}

REX_TEST_CASE_METHOD(Fixture, "A driver that cannot start refuses the title and shuts down",
                     "[gpu]") {
  for (const bool has_provider : {false, true}) {
    CAPTURE(has_provider);
    rex::test::FakeTitleContext title(rex::test::GetTestMemory());
    rex::test::FakeDriverContext context;
    BrokenDriver driver(has_provider);
    REQUIRE(driver.Initialize(context));
    CHECK_FALSE(driver.AttachTitle(rex::TitleInfo{}, title, title, title));
    CHECK(driver.GetCommandProcessor() == nullptr);
    CHECK(driver.processors == (has_provider ? 1 : 0));
    CHECK(driver.context_shutdowns == (has_provider ? 1 : 0));
    driver.DetachTitle();
    driver.Shutdown();
  }
}
