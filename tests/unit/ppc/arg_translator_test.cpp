/**
 * @file        tests/unit/ppc/arg_translator_test.cpp
 *
 * @copyright   Copyright (c) 2026 Tom Clay <tomc@tctechstuff.com>
 *              All rights reserved.
 *
 * @license     BSD 3-Clause License
 *              See LICENSE file in the project root for full license text.
 */

#include <algorithm>
#include <atomic>
#include <bit>
#include <cstdint>
#include <cstring>
#include <tuple>

#include "rex_test.h"

#include <rex/memory/mapped_ptr.h>
#include <rex/ppc/context.h>
#include <rex/ppc/call.h>

using namespace rex::ppc;

alignas(64) static u8 g_test_memory[0x10000] = {};

REX_TEST_CASE("SetIntegerArgumentValue writes stack args for index > 7", "[ppc][arg_translator]") {
  PPCContext ctx{};
  ctx.r1.u32 = 0x8000;

  ArgTranslator::SetIntegerArgumentValue(ctx, g_test_memory, 8, 0xDEADBEEF);

  u64 readback = ArgTranslator::GetIntegerArgumentValue(ctx, g_test_memory, 8);
  CHECK(readback == 0xDEADBEEF);
}

REX_TEST_CASE("SetIntegerArgumentValue writes multiple stack arguments at correct offsets",
              "[ppc][arg_translator]") {
  PPCContext ctx{};
  ctx.r1.u32 = 0x8000;
  std::memset(g_test_memory + 0x8000, 0, 0x100);

  ArgTranslator::SetIntegerArgumentValue(ctx, g_test_memory, 8, 0x11111111);
  ArgTranslator::SetIntegerArgumentValue(ctx, g_test_memory, 9, 0x22222222);
  ArgTranslator::SetIntegerArgumentValue(ctx, g_test_memory, 10, 0x33333333);

  CHECK(ArgTranslator::GetIntegerArgumentValue(ctx, g_test_memory, 8) == 0x11111111);
  CHECK(ArgTranslator::GetIntegerArgumentValue(ctx, g_test_memory, 9) == 0x22222222);
  CHECK(ArgTranslator::GetIntegerArgumentValue(ctx, g_test_memory, 10) == 0x33333333);
}

REX_TEST_CASE("SetIntegerArgumentValue works for register arguments 0 to 7",
              "[ppc][arg_translator]") {
  PPCContext ctx{};
  ArgTranslator::SetIntegerArgumentValue(ctx, g_test_memory, 0, 0xAAAA);
  ArgTranslator::SetIntegerArgumentValue(ctx, g_test_memory, 7, 0xBBBB);
  CHECK(ctx.r3.u64 == 0xAAAA);
  CHECK(ctx.r10.u64 == 0xBBBB);
}

REX_TEST_CASE("A u32 argument reads the low word of a sign extended register",
              "[ppc][arg_translator]") {
  PPCContext ctx{};
  ctx.r3.u64 = 0xFFFFFFFF00000010ull;
  CHECK(ArgTranslator::GetValue<u32>(ctx, g_test_memory,
                                     ArgPlace{.slot = 0, .slots = 1, .gpr = 0}) == 0x10);
}

REX_TEST_CASE("A 64-bit argument reads its whole register and stack slot",
              "[ppc][arg_translator]") {
  PPCContext ctx{};
  ctx.r1.u32 = 0x8000;
  ctx.r4.u64 = 0x0123456789ABCDEFull;
  const u64 stacked = 0xFEDCBA9876543210ull;
  for (i32 i = 0; i < 8; ++i) {
    g_test_memory[0x8050 + i] = static_cast<u8>(stacked >> (56 - i * 8));
  }
  CHECK(
      ArgTranslator::GetValue<u64>(ctx, g_test_memory, ArgPlace{.slot = 1, .slots = 1, .gpr = 1}) ==
      0x0123456789ABCDEFull);
  CHECK(ArgTranslator::GetValue<u64>(ctx, g_test_memory,
                                     ArgPlace{.slot = 8, .slots = 1, .stack = true}) == stacked);
}

REX_TEST_CASE("A bool argument reads only the low word of its register", "[ppc][arg_translator]") {
  PPCContext ctx{};
  ctx.r3.u64 = 0xFFFFFFFF00000000ull;
  CHECK_FALSE(
      ArgTranslator::GetValue<bool>(ctx, g_test_memory, ArgPlace{.slot = 0, .slots = 1, .gpr = 0}));
}

namespace {

u32* g_returned_pointer = nullptr;

u32* ReturnPointer() {
  return g_returned_pointer;
}

u32* AtGuest(u32 guest_address) {
  const uintptr_t host_offset = static_cast<uintptr_t>(guest_address) +
                                rex::memory::detail::PhysicalHostOffset(guest_address);
  return reinterpret_cast<u32*>(g_test_memory + host_offset);
}

}  // namespace

REX_TEST_CASE("A host pointer argument is written as its guest address", "[ppc][arg_translator]") {
  const ArgPlace arg{.slot = 0, .slots = 1, .gpr = 0};
  for (const u32 guest :
       {0x00010000u, 0x7FFFFFF0u, 0xDFFFFFFCu, 0xE0000000u, 0xE0000010u, 0xFFFFFFFCu}) {
    INFO(guest);
    PPCContext ctx{};
    ArgTranslator::SetValue(ctx, g_test_memory, arg, AtGuest(guest));
    CHECK(ctx.r3.u32 == guest);
    CHECK(ArgTranslator::GetValue<u32*>(ctx, g_test_memory, arg) == AtGuest(guest));
  }
}

REX_TEST_CASE("A null host pointer argument is written as 0", "[ppc][arg_translator]") {
  const ArgPlace arg{.slot = 0, .slots = 1, .gpr = 0};
  PPCContext ctx{};
  ctx.r3.u64 = 0x1234;
  ArgTranslator::SetValue(ctx, g_test_memory, arg, static_cast<u32*>(nullptr));
  CHECK(ctx.r3.u64 == 0);
  ctx.r3.u64 = 0x1234;
  ArgTranslator::SetValue(ctx, g_test_memory, arg, nullptr);
  CHECK(ctx.r3.u64 == 0);
}

REX_TEST_CASE("A pointer result is returned as its guest address", "[ppc][arg_translator]") {
  for (const u32 guest : {0x00010000u, 0xDFFFFFFCu, 0xE0000000u, 0xE0000010u, 0xFFFFFFFCu}) {
    INFO(guest);
    PPCContext ctx{};
    g_returned_pointer = AtGuest(guest);
    GuestToHostThunk<&ReturnPointer>(ctx, g_test_memory);
    CHECK(ctx.r3.u32 == guest);
  }
  PPCContext ctx{};
  ctx.r3.u64 = 0x1234;
  g_returned_pointer = nullptr;
  GuestToHostThunk<&ReturnPointer>(ctx, g_test_memory);
  CHECK(ctx.r3.u64 == 0);
}

REX_TEST_CASE("A register value converts to a host pointer by its low word",
              "[ppc][arg_translator]") {
  for (const u32 guest : {0x00010000u, 0x7FFFFFF0u, 0xDFFFFFFCu, 0xE0000000u, 0xE0000010u}) {
    INFO(guest);
    CHECK(ArgTranslator::GetPointerValue<u32*>(guest, g_test_memory) == AtGuest(guest));
    CHECK(ArgTranslator::GetPointerValue<u32*>(0xABCD000000000000ull | guest, g_test_memory) ==
          AtGuest(guest));
    CHECK(ArgTranslator::GetPointerValue<void*>(guest, g_test_memory) ==
          static_cast<void*>(AtGuest(guest)));
  }
  CHECK(ArgTranslator::GetPointerValue<u32*>(0, g_test_memory) == nullptr);
  CHECK(ArgTranslator::GetPointerValue<u32*>(0x1234000000000000ull, g_test_memory) == nullptr);
}

REX_TEST_CASE("A register value converts to a mapped pointer with its guest address",
              "[ppc][arg_translator]") {
  for (const u32 guest : {0x00010000u, 0xDFFFFFFCu, 0xE0000000u, 0xE0000010u}) {
    INFO(guest);
    const auto mapped =
        ArgTranslator::GetMappedPointerValue<rex::memory::MappedPtr<u32>>(guest, g_test_memory);
    CHECK(mapped.GetGuestAddress() == guest);
    CHECK(mapped.GetHostPtr() == AtGuest(guest));
  }
  const auto null =
      ArgTranslator::GetMappedPointerValue<rex::memory::MappedPtr<u32>>(0, g_test_memory);
  CHECK(null.GetGuestAddress() == 0);
  CHECK(null.GetHostPtr() == nullptr);
}

REX_TEST_CASE("A pointer argument equals the converted register value", "[ppc][arg_translator]") {
  const ArgPlace arg{.slot = 0, .slots = 1, .gpr = 0};
  PPCContext ctx{};
  ctx.r3.u64 = 0x00020040;
  CHECK(ArgTranslator::GetValue<u32*>(ctx, g_test_memory, arg) ==
        ArgTranslator::GetPointerValue<u32*>(ctx.r3.u64, g_test_memory));
}

namespace {

constexpr u32 kStackPointer = 0x8000;
constexpr u32 kFirstStackSlot = kStackPointer + 0x50;

/** A register file whose r1 lies in the test memory, with a cleared argument area above it. */
PPCContext MakeStackContext() {
  std::memset(g_test_memory + kStackPointer, 0, 0x200);
  PPCContext ctx{};
  ctx.r1.u64 = kStackPointer;
  return ctx;
}

u32 LoadWord(u32 address) {
  return *rex::memory::GuestPtr<rex::be_u32*>(g_test_memory, address);
}

u64 LoadDoubleWord(u32 address) {
  return *rex::memory::GuestPtr<rex::be_u64*>(g_test_memory, address);
}

void StoreDoubleWord(u32 address, u64 value) {
  *rex::memory::GuestPtr<rex::be_u64*>(g_test_memory, address) = value;
}

enum class Color : u8 { kRed = 3 };

struct Six {
  rex::be_u16 a;
  rex::be_u16 b;
  rex::be_u16 c;
};

struct Twelve {
  rex::be_u32 a;
  rex::be_u32 b;
  rex::be_u32 c;
};

}  // namespace

REX_TEST_CASE("The register accessors cover r3 to r10 and f1 to f13", "[ppc][arg_translator]") {
  PPCContext ctx{};
  CHECK(&ArgTranslator::GetIntegerRegister(ctx, 0) == &ctx.r3);
  CHECK(&ArgTranslator::GetIntegerRegister(ctx, 1) == &ctx.r4);
  CHECK(&ArgTranslator::GetIntegerRegister(ctx, 6) == &ctx.r9);
  CHECK(&ArgTranslator::GetIntegerRegister(ctx, 7) == &ctx.r10);
  CHECK(&ArgTranslator::GetFloatRegister(ctx, 0) == &ctx.f1);
  CHECK(&ArgTranslator::GetFloatRegister(ctx, 7) == &ctx.f8);
  CHECK(&ArgTranslator::GetFloatRegister(ctx, 12) == &ctx.f13);
}

REX_TEST_CASE("A 4 byte stack write leaves the high word of its slot", "[ppc][arg_translator]") {
  PPCContext ctx = MakeStackContext();
  StoreDoubleWord(kFirstStackSlot + 8, 0x1111111122222222ull);
  ArgTranslator::SetIntegerArgumentValue(ctx, g_test_memory, 9, 0xAAAAAAAABBBBBBBBull);
  CHECK(LoadDoubleWord(kFirstStackSlot + 8) == 0x11111111BBBBBBBBull);
  CHECK(ArgTranslator::GetIntegerArgumentValue(ctx, g_test_memory, 9) == 0xBBBBBBBBull);

  ArgTranslator::SetIntegerArgumentValue<8>(ctx, g_test_memory, 9, 0xAAAAAAAABBBBBBBBull);
  CHECK(LoadDoubleWord(kFirstStackSlot + 8) == 0xAAAAAAAABBBBBBBBull);
  CHECK(ArgTranslator::GetIntegerArgumentValue<8>(ctx, g_test_memory, 9) == 0xAAAAAAAABBBBBBBBull);
}

REX_TEST_CASE("A 4 byte register write keeps all 64 bits", "[ppc][arg_translator]") {
  PPCContext ctx{};
  ArgTranslator::SetIntegerArgumentValue(ctx, g_test_memory, 2, 0xAAAAAAAABBBBBBBBull);
  CHECK(ctx.r5.u64 == 0xAAAAAAAABBBBBBBBull);
  CHECK(ArgTranslator::GetIntegerArgumentValue(ctx, g_test_memory, 2) == 0xBBBBBBBBull);
}

REX_TEST_CASE("A float argument goes to its register, its stack slot or both",
              "[ppc][arg_translator]") {
  PPCContext ctx = MakeStackContext();
  ArgTranslator::SetValue(ctx, g_test_memory, ArgPlace{.slot = 1, .slots = 1, .fpr = 0}, 0.5f);
  CHECK(ctx.f1.f64 == 0.5);

  const ArgPlace both{.slot = 8, .slots = 1, .fpr = 1, .stack = true};
  ArgTranslator::SetValue(ctx, g_test_memory, both, 1.5f);
  CHECK(ctx.f2.f64 == 1.5);
  CHECK(LoadDoubleWord(kFirstStackSlot) == std::bit_cast<u32>(1.5f));
  StoreDoubleWord(kFirstStackSlot, 0);
  CHECK(ArgTranslator::GetValue<f32>(ctx, g_test_memory, both) == 1.5f);

  const ArgPlace single{.slot = 9, .slots = 1, .stack = true};
  ArgTranslator::SetValue(ctx, g_test_memory, single, 2.25f);
  CHECK(LoadWord(kFirstStackSlot + 12) == std::bit_cast<u32>(2.25f));
  CHECK(ArgTranslator::GetValue<f32>(ctx, g_test_memory, single) == 2.25f);

  const ArgPlace whole{.slot = 10, .slots = 1, .stack = true};
  ArgTranslator::SetValue(ctx, g_test_memory, whole, -6.125);
  CHECK(LoadDoubleWord(kFirstStackSlot + 16) == std::bit_cast<u64>(-6.125));
  CHECK(ArgTranslator::GetValue<f64>(ctx, g_test_memory, whole) == -6.125);
}

REX_TEST_CASE("Small and signed arguments convert through the low word", "[ppc][arg_translator]") {
  const ArgPlace arg{.slot = 0, .slots = 1, .gpr = 0};
  PPCContext ctx{};
  ArgTranslator::SetValue(ctx, g_test_memory, arg, i32{-5});
  CHECK(ctx.r3.u32 == 0xFFFFFFFBu);
  CHECK(ArgTranslator::GetValue<i32>(ctx, g_test_memory, arg) == -5);
  ArgTranslator::SetValue(ctx, g_test_memory, arg, i64{-6});
  CHECK(ctx.r3.s64 == -6);
  CHECK(ArgTranslator::GetValue<i64>(ctx, g_test_memory, arg) == -6);
  ArgTranslator::SetValue(ctx, g_test_memory, arg, Color::kRed);
  CHECK(ctx.r3.u64 == 3);
  CHECK(ArgTranslator::GetValue<Color>(ctx, g_test_memory, arg) == Color::kRed);
  ArgTranslator::SetValue(ctx, g_test_memory, arg, true);
  CHECK(ctx.r3.u64 == 1);
}

namespace {

using Mixed = std::tuple<u32, f64, u32, f32, u64, u32*, bool, u32, u32, f32, u64>;

Mixed g_mixed;

u32 TakeMixed(u32 a, f64 b, u32 c, f32 d, u64 e, u32* f, bool g, u32 h, u32 i, f32 j, u64 k) {
  g_mixed = {a, b, c, d, e, f, g, h, i, j, k};
  return 0x99;
}

std::atomic<bool> g_stop{false};
u32 g_stop_runs = 0;

u32 StopSelf() {
  ++g_stop_runs;
  g_stop.store(true, std::memory_order_release);
  return 0x55;
}

f32 AddOne(f32 value) {
  return value + 1.0f;
}

ByValue<Six> MakeSix(u16 first) {
  return {Six{first, static_cast<u16>(first + 1), static_cast<u16>(first + 2)}};
}

i32 Negative() {
  return -2;
}

}  // namespace

REX_TEST_CASE("A tuple written as guest arguments reaches a native function",
              "[ppc][arg_translator]") {
  PPCContext ctx = MakeStackContext();
  Mixed sent{1,    0.25, 3,          0.5f, 0x5555555566666666ull, AtGuest(0x4000),
             true, 8,    0xDEADBEEF, 9.5f, 0xBBBBBBBBCCCCCCCCull};
  TranslateArgsToGuest(ctx, g_test_memory, sent);

  CHECK(ctx.r3.u64 == 1);
  CHECK(ctx.r4.u64 == 0);
  CHECK(ctx.f1.f64 == 0.25);
  CHECK(ctx.r5.u64 == 3);
  CHECK(ctx.r6.u64 == 0);
  CHECK(ctx.f2.f64 == 0.5);
  CHECK(ctx.r7.u64 == 0x5555555566666666ull);
  CHECK(ctx.r8.u64 == 0x4000);
  CHECK(ctx.r9.u64 == 1);
  CHECK(ctx.r10.u64 == 8);
  CHECK(LoadWord(kFirstStackSlot + 4) == 0xDEADBEEF);
  CHECK(ctx.f3.f64 == 9.5);
  CHECK(LoadWord(kFirstStackSlot + 12) == std::bit_cast<u32>(9.5f));
  CHECK(LoadDoubleWord(kFirstStackSlot + 16) == 0xBBBBBBBBCCCCCCCCull);

  g_mixed = {};
  GuestToHostThunk<&TakeMixed>(ctx, g_test_memory);
  CHECK((g_mixed == sent));
  CHECK(ctx.r3.u64 == 0x99);
}

REX_TEST_CASE("A stop request made by a native function throws after its result is stored",
              "[ppc][arg_translator]") {
  PPCContext ctx = MakeStackContext();
  g_stop = false;
  g_stop_runs = 0;
  ctx.stop_requested = &g_stop;
  CHECK_THROWS_AS(GuestToHostThunk<&StopSelf>(ctx, g_test_memory), rex::ThreadStop);
  CHECK(g_stop_runs == 1);
  CHECK(ctx.r3.u64 == 0x55);

  CHECK_THROWS_AS(GuestToHostThunk<&StopSelf>(ctx, g_test_memory), rex::ThreadStop);
  CHECK(g_stop_runs == 1);

  ctx.r3.u64 = 0;
  CHECK_THROWS_AS((GuestToHostThunk<&StopSelf, false>(ctx, g_test_memory)), rex::ThreadStop);
  CHECK(g_stop_runs == 2);
  CHECK(ctx.r3.u64 == 0x55);
}

REX_TEST_CASE("A native result reaches the register of its type", "[ppc][arg_translator]") {
  PPCContext ctx = MakeStackContext();
  ctx.f1.f64 = 1.25;
  ctx.r3.u64 = 0x1234;
  GuestToHostThunk<&AddOne>(ctx, g_test_memory);
  CHECK(ctx.f1.f64 == 2.25);
  CHECK(ctx.r3.u64 == 0x1234);

  GuestToHostThunk<&Negative>(ctx, g_test_memory);
  CHECK(ctx.r3.s64 == -2);

  ctx.r3.u64 = 0x10;
  GuestToHostThunk<&MakeSix>(ctx, g_test_memory);
  CHECK(ctx.r3.u64 == 0x0010001100120000ull);
}

REX_TEST_CASE("Guest result registers convert to the return type", "[ppc][arg_translator]") {
  PPCRegister r3{};
  PPCRegister f1{};
  PPCVRegister v1{};
  r3.u64 = 0xABCD000000004000ull;
  f1.f64 = 3.5;
  v1.u32[2] = 77;
  CHECK(LoadGuestResult<u32>(g_test_memory, r3, f1, v1, 0) == 0x4000);
  CHECK(LoadGuestResult<u64>(g_test_memory, r3, f1, v1, 0) == 0xABCD000000004000ull);
  CHECK(LoadGuestResult<u32*>(g_test_memory, r3, f1, v1, 0) == AtGuest(0x4000));
  CHECK(LoadGuestResult<f32>(g_test_memory, r3, f1, v1, 0) == 3.5f);
  CHECK(LoadGuestResult<f64>(g_test_memory, r3, f1, v1, 0) == 3.5);
  CHECK(LoadGuestResult<PPCVRegister>(g_test_memory, r3, f1, v1, 0).u32[2] == 77);
  r3.u64 = 0xABCD000000000000ull;
  CHECK(LoadGuestResult<u32*>(g_test_memory, r3, f1, v1, 0) == nullptr);
  r3.u64 = 0x0010001100120000ull;
  CHECK(LoadGuestResult<ByValue<Six>>(g_test_memory, r3, f1, v1, 0).value.c == 0x12);
}

namespace {

u32 g_hidden_address = 0;
u32 g_last_argument = 0;
u32 g_guest_r1 = 0;
u32 g_guest_csr = 0;

/** Overwrites registers and changes the float control value. */
void Scramble(PPCContext& ctx, u8*) {
  ctx.r3.u64 += 1;
  ctx.r4.u64 = ctx.r20.u64 = ctx.lr = ctx.ctr.u64 = 0xDEAD;
  ctx.f20.f64 = -1.0;
  ctx.v100.u32[0] = 0xDEAD;
  ctx.cr6.SetRaw(0xF);
  ctx.fpscr.csr ^= static_cast<u32>(PPCFPSCRRegister::kFlushMask);
  g_guest_csr = ctx.fpscr.csr;
}

/** Fills the hidden result from its own arguments, 2 of them on the stack. */
void ReturnTwelve(PPCContext& ctx, u8* base) {
  g_guest_r1 = ctx.r1.u32;
  g_hidden_address = ctx.r3.u32;
  g_last_argument = LoadWord(ctx.r1.u32 + 0x50 + 8 + 4);
  const Twelve value{ctx.r4.u32, g_last_argument, LoadWord(ctx.r1.u32 + 0x50 + 4)};
  std::memcpy(base + g_hidden_address, &value, sizeof(value));
}

void Throwing(PPCContext& ctx, u8*) {
  ctx.r31.u64 = 0x31;
  throw rex::ThreadStop{};
}

}  // namespace

REX_TEST_CASE("A call restores every register except the float control value",
              "[ppc][arg_translator]") {
  PPCContext ctx = MakeStackContext();
  ctx.r3.u64 = 3;
  ctx.r4.u64 = 4;
  ctx.r20.u64 = 20;
  ctx.lr = 0x82000000;
  ctx.ctr.u64 = 5;
  ctx.f1.f64 = 1.0;
  ctx.f20.f64 = 20.0;
  ctx.v100.u32[0] = 100;
  ctx.cr6.SetRaw(0x2);
  const u32 csr = ctx.fpscr.csr;

  CHECK(Call<u32>(ctx, g_test_memory, Scramble, u32{41}) == 42);

  CHECK(ctx.r1.u64 == kStackPointer);
  CHECK(ctx.r3.u64 == 3);
  CHECK(ctx.r4.u64 == 4);
  CHECK(ctx.r20.u64 == 20);
  CHECK(ctx.lr == 0x82000000);
  CHECK(ctx.ctr.u64 == 5);
  CHECK(ctx.f1.f64 == 1.0);
  CHECK(ctx.f20.f64 == 20.0);
  CHECK(ctx.v100.u32[0] == 100);
  CHECK(ctx.cr6.GetRaw() == 0x2);
  CHECK(ctx.fpscr.csr == g_guest_csr);
  CHECK(ctx.fpscr.csr != csr);
}

REX_TEST_CASE("A hidden result lies above the stack arguments of a call", "[ppc][arg_translator]") {
  PPCContext ctx = MakeStackContext();
  const auto result = Call<ByValue<Twelve>>(ctx, g_test_memory, ReturnTwelve, u32{1}, u32{2},
                                            u32{3}, u32{4}, u32{5}, u32{6}, u32{7}, u32{8}, u32{9});
  CHECK(g_guest_r1 == kStackPointer - 0x50 - 0x10 - 0x10);
  CHECK(g_hidden_address == g_guest_r1 + 0x50 + 0x10);
  CHECK(result.value.a == 1);
  CHECK(result.value.b == 9);
  CHECK(result.value.c == 8);
  CHECK(ctx.r1.u64 == kStackPointer);
}

REX_TEST_CASE("An exception out of a call leaves the register file as it was",
              "[ppc][arg_translator]") {
  PPCContext ctx = MakeStackContext();
  CHECK_THROWS_AS(Call<void>(ctx, g_test_memory, Throwing), rex::ThreadStop);
  CHECK(ctx.r31.u64 == 0x31);
  CHECK(ctx.r1.u32 == kStackPointer - 0x50);
}

namespace {

f64 Scale(const f32& factor, const u32& count) {
  return static_cast<f64>(factor) * count;
}

}  // namespace

REX_TEST_CASE("Const and reference arguments travel like their plain types",
              "[ppc][arg_translator]") {
  PPCContext ctx = MakeStackContext();
  const f32 factor = 0.5f;
  const u32 count = 6;
  TranslateArgsToGuest(ctx, g_test_memory, std::tuple<const f32&, const u32>(factor, count));
  CHECK(ctx.f1.f64 == 0.5);
  CHECK(ctx.r3.u64 == 0);
  CHECK(ctx.r4.u64 == 6);

  GuestToHostThunk<&Scale>(ctx, g_test_memory);
  CHECK(ctx.f1.f64 == 3.0);
}

namespace {

rex::be_f64 g_big_endian_sum;
rex::be_u16 g_big_endian_short;

rex::be_f32 AddBigEndian(rex::be_u32 a, rex::be_f32 b, rex::be_f64 c, rex::be_u16 d) {
  g_big_endian_sum = a.Get() + b.Get() + c.Get();
  g_big_endian_short = d;
  return b;
}

rex::be_i32 NegativeBigEndian() {
  return -2;
}

}  // namespace

REX_TEST_CASE("A big endian argument reads as the number in its register",
              "[ppc][arg_translator]") {
  PPCContext ctx = MakeStackContext();
  ctx.r3.u64 = 0x11223344;
  const ArgPlace first{.slot = 0, .slots = 1, .gpr = 0};
  const auto word = ArgTranslator::GetValue<rex::be_u32>(ctx, g_test_memory, first);
  CHECK(word.Get() == 0x11223344u);
  CHECK(word.value == 0x44332211u);

  const ArgPlace stack{.slot = 8, .slots = 1, .stack = true};
  ArgTranslator::SetValue(ctx, g_test_memory, stack, rex::be_f32(2.25f));
  CHECK(LoadWord(kFirstStackSlot + 4) == std::bit_cast<u32>(2.25f));
  CHECK(ArgTranslator::GetValue<rex::be_f32>(ctx, g_test_memory, stack).Get() == 2.25f);
}

REX_TEST_CASE("Big endian numbers reach a native function and come back as its result",
              "[ppc][arg_translator]") {
  PPCContext ctx = MakeStackContext();
  TranslateArgsToGuest(ctx, g_test_memory,
                       std::tuple<rex::be_u32, rex::be_f32, rex::be_f64, rex::be_u16>(
                           u32{4}, 0.5f, 0.25, u16{0x1234}));
  CHECK(ctx.r3.u64 == 4);
  CHECK(ctx.f1.f64 == 0.5);
  CHECK(ctx.f2.f64 == 0.25);
  CHECK(ctx.r6.u64 == 0x1234);

  GuestToHostThunk<&AddBigEndian>(ctx, g_test_memory);
  CHECK(g_big_endian_sum.Get() == 4.75);
  CHECK(g_big_endian_short.Get() == 0x1234);
  CHECK(ctx.f1.f64 == 0.5);
  CHECK(ctx.r3.u64 == 4);

  GuestToHostThunk<&NegativeBigEndian>(ctx, g_test_memory);
  CHECK(ctx.r3.s64 == -2);
}

REX_TEST_CASE("A big endian guest result holds the number of its register",
              "[ppc][arg_translator]") {
  PPCRegister r3{};
  PPCRegister f1{};
  const PPCVRegister v1{};
  r3.u64 = 0x11223344;
  f1.f64 = 3.5;
  CHECK(LoadGuestResult<rex::be_u32>(g_test_memory, r3, f1, v1, 0).Get() == 0x11223344u);
  CHECK(LoadGuestResult<rex::be_f32>(g_test_memory, r3, f1, v1, 0).Get() == 3.5f);
}
