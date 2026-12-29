/**
 * @file        ppc/call.h
 *
 * @copyright   Copyright (c) 2026 Tom Clay <tomc@tctechstuff.com>
 *              All rights reserved.
 *
 * @license     BSD 3-Clause License
 *              See LICENSE file in the project root for full license text.
 */

/*
 * Earlier versions of this file had parts derived from UnleashedRecomp. Those parts have been
 * rewritten.
 */

#pragma once

#include <algorithm>
#include <array>
#include <atomic>
#include <bit>
#include <concepts>
#include <cstdint>
#include <cstring>
#include <tuple>
#include <type_traits>
#include <utility>
#include <vector>

#include <rex/assert.h>
#include <rex/logging/log_category.h>
#include <rex/memory/mapped_ptr.h>
#include <rex/ppc/seh.h>
#include <rex/ppc/context.h>
#include <rex/types.h>
#include <rex/ppc/recompiled_code.h>

namespace rex::ppc {

template <typename T>
concept BigEndianType = is_be_type_v<T>;

template <typename T>
concept MappedPtrType = memory::is_mapped_ptr_v<T>;

/** An f32 or an f64, which travel in float registers. */
template <typename T>
concept FloatType = std::same_as<T, f32> || std::same_as<T, f64>;

/** A 128 bit vector value, which travels in v1 to v13 or in a 16 byte aligned stack slot pair. */
template <typename T>
concept VectorType = std::is_same_v<std::remove_cvref_t<T>, PPCVRegister>;

/**
 * A structure passed or returned by value in guest layout.
 *
 * @tparam T A trivially copyable structure made of be_ fields.
 */
template <typename T>
struct ByValue {
  T value;
};

template <typename T>
struct IsByValue : std::false_type {};

template <typename T>
struct IsByValue<ByValue<T>> : std::true_type {};

template <typename T>
concept ByValueType = IsByValue<std::remove_cvref_t<T>>::value;

/**
 * Size in bytes of the structure a ByValue holds.
 */
template <ByValueType T>
inline constexpr size_t kByValueSize = sizeof(std::declval<std::remove_cvref_t<T>>().value);

/** A ByValue structure over 8 bytes, returned through a pointer the caller passes. */
template <typename T>
concept HiddenReturnType = ByValueType<T> && kByValueSize<T> > sizeof(u64);

/** Returns the number of 8 byte image slots a structure takes. */
constexpr u32 ByValueSlots(size_t size) {
  return static_cast<u32>((size + sizeof(u64) - 1) / sizeof(u64));
}

/**
 * Reports whether a structure sits at the low end of its slot instead of the start.
 *
 * @return True when the size is a power of 2 under 8.
 */
constexpr bool IsRightJustified(size_t size) {
  return size < sizeof(u64) && std::has_single_bit(size);
}

/** A plain type that is not a pointer, a big endian type, a MappedPtr, a vector or a structure. */
template <typename T>
concept PlainType = !std::is_pointer_v<T> && !BigEndianType<T> && !MappedPtrType<T> &&
                    !VectorType<T> && !ByValueType<T>;

/** A plain type that travels in an argument slot, which an integer, a bool and an enum do. */
template <typename T>
concept SlotType = PlainType<T> && !FloatType<T>;

/**
 * Where one argument travels. The argument image is an array of 8 byte slots, the first 8 of them
 * held in r3 to r10 and the others in the caller's frame.
 */
struct ArgPlace {
  u32 slot = 0;       /**< First slot of the argument. */
  u32 slots = 0;      /**< Number of slots it takes, 0 for a vector in a register. */
  i32 gpr = -1;       /**< First integer register, 0 is r3, -1 for none. */
  i32 fpr = -1;       /**< Float register, 0 is f1, -1 for none. */
  i32 vr = -1;        /**< Vector register, 0 is v1, -1 for none. */
  bool stack = false; /**< Whether any part lies in stack memory. */
};

namespace detail {

/** The integer argument registers in order. */
inline constexpr std::array kIntegerArgumentRegisters = {
    &PPCContext::r3, &PPCContext::r4, &PPCContext::r5, &PPCContext::r6,
    &PPCContext::r7, &PPCContext::r8, &PPCContext::r9, &PPCContext::r10,
};

/** The float argument registers in order. */
inline constexpr std::array kFloatArgumentRegisters = {
    &PPCContext::f1,  &PPCContext::f2,  &PPCContext::f3,  &PPCContext::f4, &PPCContext::f5,
    &PPCContext::f6,  &PPCContext::f7,  &PPCContext::f8,  &PPCContext::f9, &PPCContext::f10,
    &PPCContext::f11, &PPCContext::f12, &PPCContext::f13,
};

/** Offset of the 32 bit value inside an 8 byte big endian slot. */
inline constexpr u32 kLowWordOffset = sizeof(u32);

/** A type the guest sees as a 32 bit address. */
template <typename T>
concept GuestAddressType = std::is_pointer_v<T> || std::is_null_pointer_v<T> || MappedPtrType<T>;

/** Bytes of a host type in the guest, where every address has 4. */
template <typename T>
inline constexpr size_t kGuestSize = GuestAddressType<T> ? sizeof(u32) : sizeof(T);

/**
 * Converts a value to the content of an integer register. Signed types sign extend and pointers
 * become guest addresses, 0 for null.
 */
template <typename T>
constexpr u64 ToRegister([[maybe_unused]] const u8* base, const T& value) noexcept {
  if constexpr (std::is_null_pointer_v<T>) {
    return 0;
  } else if constexpr (MappedPtrType<T>) {
    return value.GetGuestAddress();
  } else if constexpr (std::is_pointer_v<T>) {
    return rex::memory::HostPtrToGuest(base, reinterpret_cast<const void*>(value));
  } else {
    return static_cast<u64>(value);
  }
}

/** Converts the content of an integer register to an integer, a bool or an enum. */
template <SlotType T>
constexpr T FromRegister(u64 content) noexcept {
  return static_cast<T>(content);
}

}  // namespace detail

/** Reads and writes function arguments in the guest calling convention. */
struct ArgTranslator {
  /** Number of integer argument registers, r3 to r10. */
  static constexpr size_t kIntegerRegisters = detail::kIntegerArgumentRegisters.size();
  /** Number of float argument registers, f1 to f13. */
  static constexpr size_t kFloatRegisters = detail::kFloatArgumentRegisters.size();
  /** Number of vector argument registers, v1 to v13. */
  static constexpr size_t kVectorRegisters = 13;

  /**
   * @param slot The argument slot, under kIntegerRegisters. A larger one gives the last register.
   * @return r3 for slot 0 through r10 for slot 7.
   */
  static constexpr PPCRegister& GetIntegerRegister(PPCContext& ctx, size_t slot) noexcept {
    return ctx.*detail::kIntegerArgumentRegisters[std::min(slot, kIntegerRegisters - 1)];
  }

  /**
   * @param ordinal The float argument index, under kFloatRegisters. A larger one gives the last
   *        register.
   * @return f1 for index 0 through f13 for index 12.
   */
  static constexpr PPCRegister& GetFloatRegister(PPCContext& ctx, size_t ordinal) noexcept {
    return ctx.*detail::kFloatArgumentRegisters[std::min(ordinal, kFloatRegisters - 1)];
  }

  /**
   * @param ordinal The vector argument index, under kVectorRegisters.
   * @return v1 for index 0 through v13 for index 12.
   */
  static constexpr PPCVRegister& GetVectorRegister(PPCContext& ctx, size_t ordinal) noexcept {
    PPCVRegister* registers[] = {&ctx.v1, &ctx.v2, &ctx.v3,  &ctx.v4,  &ctx.v5,  &ctx.v6, &ctx.v7,
                                 &ctx.v8, &ctx.v9, &ctx.v10, &ctx.v11, &ctx.v12, &ctx.v13};
    return *registers[ordinal];
  }

  /**
   * Returns the guest address of an argument image slot past the integer registers.
   *
   * @param ctx The register file at the callee's entry.
   * @param slot The slot, at least kIntegerRegisters.
   */
  static constexpr u32 GetStackSlotAddress(const PPCContext& ctx, size_t slot) noexcept {
    return ctx.r1.u32 + 0x50 + static_cast<u32>((slot - kIntegerRegisters) * 8);
  }

  /**
   * Reads an integer argument.
   *
   * @tparam Bytes The size of the argument, 8 for the whole slot. Up to 4 reads the low word.
   * @param slot The argument slot, counted from 0.
   * @return The value, zero extended.
   */
  template <size_t Bytes = sizeof(u32)>
  static constexpr u64 GetIntegerArgumentValue(const PPCContext& ctx, u8* base,
                                               size_t slot) noexcept {
    constexpr bool kWholeSlot = Bytes > sizeof(u32);
    if (slot < kIntegerRegisters) {
      const PPCRegister& source = ctx.*detail::kIntegerArgumentRegisters[slot];
      return kWholeSlot ? source.u64 : source.u32;
    }
    const u32 address = GetStackSlotAddress(ctx, slot);
    if constexpr (kWholeSlot) {
      return *rex::memory::GuestPtr<const be_u64*>(base, address);
    } else {
      return *rex::memory::GuestPtr<const be_u32*>(base, address + detail::kLowWordOffset);
    }
  }

  /**
   * Reads a float argument from its register, or from its stack slot when it has none.
   *
   * @param single Whether the argument is an f32, which a stack slot holds in its low word.
   */
  static f64 GetFloatArgumentValue(const PPCContext& ctx, u8* base, const ArgPlace& arg,
                                   bool single) noexcept {
    if (arg.fpr >= 0) {
      return (ctx.*detail::kFloatArgumentRegisters[static_cast<size_t>(arg.fpr)]).f64;
    }
    if (single) {
      return std::bit_cast<f32>(
          static_cast<u32>(GetIntegerArgumentValue<sizeof(f32)>(ctx, base, arg.slot)));
    }
    return std::bit_cast<f64>(GetIntegerArgumentValue<sizeof(f64)>(ctx, base, arg.slot));
  }

  /**
   * Writes an integer argument.
   *
   * @tparam Bytes The size of the argument, 8 for the whole slot. Up to 4 writes only the low word
   *         of a stack slot. A register always takes all 64 bits.
   * @param slot The argument slot, counted from 0.
   */
  template <size_t Bytes = sizeof(u32)>
  static constexpr void SetIntegerArgumentValue(PPCContext& ctx, u8* base, size_t slot,
                                                u64 value) noexcept {
    if (slot < kIntegerRegisters) {
      GetIntegerRegister(ctx, slot).u64 = value;
      return;
    }
    const u32 address = GetStackSlotAddress(ctx, slot);
    if constexpr (Bytes > sizeof(u32)) {
      *rex::memory::GuestPtr<be_u64*>(base, address) = value;
    } else {
      *rex::memory::GuestPtr<be_u32*>(base, address + detail::kLowWordOffset) =
          static_cast<u32>(value);
    }
  }

  /**
   * Writes a float argument to its register and its stack slot, whichever of the two it has.
   *
   * @param single Whether the argument is an f32, which a stack slot holds in its low word.
   */
  static void SetFloatArgumentValue(PPCContext& ctx, u8* base, const ArgPlace& arg, f64 value,
                                    bool single) noexcept {
    const bool in_register = arg.fpr >= 0;
    if (in_register) {
      GetFloatRegister(ctx, static_cast<size_t>(arg.fpr)).f64 = value;
    }
    if (in_register && !arg.stack) {
      return;
    }
    const u32 address = GetStackSlotAddress(ctx, arg.slot);
    if (single) {
      *rex::memory::GuestPtr<be_u32*>(base, address + detail::kLowWordOffset) =
          std::bit_cast<u32>(static_cast<f32>(value));
    } else {
      *rex::memory::GuestPtr<be_u64*>(base, address) = std::bit_cast<u64>(value);
    }
  }

  /**
   * Reads a vector argument from its register or its 16 byte stack slot pair.
   *
   * @return The vector. Its stack image is the byte reversed register.
   */
  static PPCVRegister GetVectorArgumentValue(const PPCContext& ctx, u8* base,
                                             const ArgPlace& arg) noexcept {
    if (arg.vr >= 0) {
      return GetVectorRegister(const_cast<PPCContext&>(ctx), static_cast<size_t>(arg.vr));
    }
    PPCVRegister result{};
    const u8* image = rex::memory::GuestPtr<const u8*>(base, GetStackSlotAddress(ctx, arg.slot));
    for (size_t i = 0; i < sizeof(PPCVRegister); ++i) {
      result.u8[i] = image[sizeof(PPCVRegister) - 1 - i];
    }
    return result;
  }

  /**
   * Writes a vector argument to its register or its 16 byte stack slot pair.
   *
   * @param value The vector, stored byte reversed in the stack image.
   */
  static void SetVectorArgumentValue(PPCContext& ctx, u8* base, const ArgPlace& arg,
                                     const PPCVRegister& value) noexcept {
    if (arg.vr >= 0) {
      GetVectorRegister(ctx, static_cast<size_t>(arg.vr)) = value;
      return;
    }
    u8* image = rex::memory::GuestPtr<u8*>(base, GetStackSlotAddress(ctx, arg.slot));
    for (size_t i = 0; i < sizeof(PPCVRegister); ++i) {
      image[sizeof(PPCVRegister) - 1 - i] = value.u8[i];
    }
  }

  /** Reads a structure argument from its registers and stack slots. */
  template <ByValueType T>
  static T GetValue(PPCContext& ctx, u8* base, const ArgPlace& arg) noexcept {
    constexpr size_t kSize = kByValueSize<T>;
    u8 image[ByValueSlots(kSize) * sizeof(u64)]{};
    for (u32 k = 0; k < arg.slots; ++k) {
      const size_t slot = arg.slot + k;
      const u64 word = slot < kIntegerRegisters ? GetIntegerRegister(ctx, slot).u64
                                                : static_cast<u64>(*rex::memory::GuestPtr<be_u64*>(
                                                      base, GetStackSlotAddress(ctx, slot)));
      for (size_t b = 0; b < sizeof(u64); ++b) {
        image[k * sizeof(u64) + b] = static_cast<u8>(word >> (56 - 8 * b));
      }
    }
    T result{};
    std::memcpy(&result.value, image + (IsRightJustified(kSize) ? sizeof(u64) - kSize : 0), kSize);
    return result;
  }

  /** Writes a structure argument to its registers and stack slots. */
  template <ByValueType T>
  static void SetByValueArgumentValue(PPCContext& ctx, u8* base, const ArgPlace& arg,
                                      const T& value) noexcept {
    constexpr size_t kSize = kByValueSize<T>;
    u8 image[ByValueSlots(kSize) * sizeof(u64)]{};
    std::memcpy(image + (IsRightJustified(kSize) ? sizeof(u64) - kSize : 0), &value.value, kSize);
    for (u32 k = 0; k < arg.slots; ++k) {
      u64 word = 0;
      for (size_t b = 0; b < sizeof(u64); ++b) {
        word = (word << 8) | image[k * sizeof(u64) + b];
      }
      const size_t slot = arg.slot + k;
      if (slot < kIntegerRegisters) {
        GetIntegerRegister(ctx, slot).u64 = word;
      } else {
        *rex::memory::GuestPtr<be_u64*>(base, GetStackSlotAddress(ctx, slot)) = word;
      }
    }
  }

  /** Reads a big endian argument, which travels as its native type. */
  template <BigEndianType T>
  static T GetValue(PPCContext& ctx, u8* base, const ArgPlace& arg) noexcept {
    return T(GetValue<typename T::value_type>(ctx, base, arg));
  }

  /**
   * Reads a mapped pointer argument.
   *
   * @return The mapped pointer, null when the argument is 0.
   */
  template <MappedPtrType T>
  static T GetValue(PPCContext& ctx, u8* base, const ArgPlace& arg) noexcept {
    return GetMappedPointerValue<T>(GetIntegerArgumentValue(ctx, base, arg.slot), base);
  }

  /**
   * Converts the value of an integer register to a mapped pointer.
   *
   * @param value Register value whose low 32 bits are the guest address.
   * @return The mapped pointer, null when the address is 0.
   */
  template <MappedPtrType T>
  static T GetMappedPointerValue(u64 value, u8* base) noexcept {
    using InnerT = memory::MappedPtrInnerType<T>::type;
    const u32 guest_addr = static_cast<u32>(value);
    if (guest_addr == 0) {
      return T(nullptr);
    }
    return T(rex::memory::GuestPtr<InnerT*>(base, guest_addr), guest_addr);
  }

  template <VectorType T>
  static T GetValue(PPCContext& ctx, u8* base, const ArgPlace& arg) noexcept {
    return GetVectorArgumentValue(ctx, base, arg);
  }

  /** Reads an integer, bool or enum argument from the register or stack slot of its place. */
  template <SlotType T>
  static constexpr T GetValue(PPCContext& ctx, u8* base, const ArgPlace& arg) noexcept {
    return detail::FromRegister<T>(GetIntegerArgumentValue<sizeof(T)>(ctx, base, arg.slot));
  }

  /** Reads a float argument, which a register holds in double precision for both types. */
  template <FloatType T>
  static T GetValue(PPCContext& ctx, u8* base, const ArgPlace& arg) noexcept {
    constexpr bool kSingle = sizeof(T) == sizeof(f32);
    return static_cast<T>(GetFloatArgumentValue(ctx, base, arg, kSingle));
  }

  /**
   * Reads a pointer argument.
   *
   * @return The host pointer, null when the argument is 0.
   */
  template <typename T>
    requires std::is_pointer_v<T>
  static constexpr T GetValue(PPCContext& ctx, u8* base, const ArgPlace& arg) noexcept {
    return GetPointerValue<T>(GetIntegerArgumentValue(ctx, base, arg.slot), base);
  }

  /**
   * Converts the value of an integer register to a host pointer.
   *
   * @param value Register value whose low 32 bits are the guest address.
   * @return The host pointer, null when the address is 0.
   */
  template <typename T>
    requires std::is_pointer_v<T>
  static constexpr T GetPointerValue(u64 value, u8* base) noexcept {
    const auto address = static_cast<u32>(value);
    return address != 0 ? rex::memory::GuestPtr<T>(base, address) : nullptr;
  }

  /** Writes an argument of any supported type. */
  template <typename T>
  static constexpr void SetValue(PPCContext& ctx, u8* base, const ArgPlace& arg, T value) noexcept {
    if constexpr (BigEndianType<T>) {
      SetValue<typename T::value_type>(ctx, base, arg, value.Get());
    } else if constexpr (FloatType<T>) {
      SetFloatArgumentValue(ctx, base, arg, value, std::is_same_v<T, f32>);
    } else if constexpr (VectorType<T>) {
      SetVectorArgumentValue(ctx, base, arg, value);
    } else if constexpr (ByValueType<T>) {
      SetByValueArgumentValue(ctx, base, arg, value);
    } else {
      SetIntegerArgumentValue<detail::kGuestSize<T>>(ctx, base, arg.slot,
                                                     detail::ToRegister(base, value));
    }
  }
};

namespace detail {

/** Hands out the places of an argument list from left to right. */
class ArgPlacer {
 public:
  /** Returns the place of the next argument, which has type T. */
  template <typename T>
  constexpr ArgPlace Next() {
    if constexpr (BigEndianType<T>) {
      return Next<typename T::value_type>();
    } else if constexpr (VectorType<T>) {
      return NextVector();
    } else if constexpr (FloatType<T>) {
      return NextFloat();
    } else if constexpr (ByValueType<T>) {
      return NextWords(ByValueSlots(kByValueSize<T>));
    } else {
      return NextWords(1);
    }
  }

 private:
  static constexpr u32 kRegisterSlots = static_cast<u32>(ArgTranslator::kIntegerRegisters);

  constexpr ArgPlace TakeSlots(u32 count) {
    const u32 first = next_slot_;
    next_slot_ += count;
    return ArgPlace{.slot = first, .slots = count, .stack = next_slot_ > kRegisterSlots};
  }

  /** An integer, a pointer or a structure, which may start in r10 and go on in stack memory. */
  constexpr ArgPlace NextWords(u32 count) {
    ArgPlace place = TakeSlots(count);
    if (place.slot < kRegisterSlots) {
      place.gpr = static_cast<i32>(place.slot);
    }
    return place;
  }

  /** A float, which leaves the integer register of its slot unused. */
  constexpr ArgPlace NextFloat() {
    ArgPlace place = TakeSlots(1);
    if (floats_ < ArgTranslator::kFloatRegisters) {
      place.fpr = static_cast<i32>(floats_++);
    } else {
      place.stack = true;
    }
    return place;
  }

  /** A vector, which takes slots only without a register, in stack memory aligned to 16 bytes. */
  constexpr ArgPlace NextVector() {
    if (vectors_ < ArgTranslator::kVectorRegisters) {
      return ArgPlace{.slot = next_slot_, .vr = static_cast<i32>(vectors_++)};
    }
    next_slot_ = std::max(next_slot_ + next_slot_ % 2, kRegisterSlots);
    return TakeSlots(2);
  }

  u32 next_slot_ = 0;
  size_t floats_ = 0;
  size_t vectors_ = 0;
};

}  // namespace detail

/**
 * Places a list of argument types.
 *
 * An argument takes the integer register of its slot, so an integer after a float skips a register.
 * A const or reference type has the place of the type under it.
 *
 * @return One place per type, in order.
 */
template <typename... Args>
constexpr std::array<ArgPlace, sizeof...(Args)> PlaceArgs() {
  [[maybe_unused]] detail::ArgPlacer placer;
  // A braced list evaluates its elements from left to right.
  return std::array<ArgPlace, sizeof...(Args)>{
      placer.template Next<std::remove_cvref_t<Args>>()...};
}

/**
 * Places the arguments of a function signature.
 *
 * @return One place per parameter. The pointer a hidden return passes in r3 shifts them all and has
 *         no place of its own here.
 */
template <typename R, typename... Args>
constexpr auto PlaceSignatureArgs(R (*)(Args...)) {
  if constexpr (HiddenReturnType<R>) {
    constexpr auto kWithPointer = PlaceArgs<u32, Args...>();
    std::array<ArgPlace, sizeof...(Args)> places{};
    std::copy(kWithPointer.begin() + 1, kWithPointer.end(), places.begin());
    return places;
  } else {
    return PlaceArgs<Args...>();
  }
}

/** Places the arguments of a function known at compile time. */
template <auto Func>
constexpr auto PlaceFunctionArgs() {
  return PlaceSignatureArgs(Func);
}

/**
 * Writes the elements of a tuple to the guest registers and stack as the arguments of a call.
 *
 * @param ctx The register file, r1 at the frame the callee is entered with.
 */
template <typename... TArgs>
void TranslateArgsToGuest([[maybe_unused]] PPCContext& ctx, [[maybe_unused]] u8* base,
                          [[maybe_unused]] const std::tuple<TArgs...>& tpl) noexcept {
  static constexpr auto kPlaces = PlaceArgs<TArgs...>();
  [&]<size_t... I>(std::index_sequence<I...>) {
    (ArgTranslator::SetValue<std::remove_cvref_t<TArgs>>(ctx, base, kPlaces[I], std::get<I>(tpl)),
     ...);
  }(std::index_sequence_for<TArgs...>{});
}

/** Writes a structure to guest memory in guest layout, a vector byte reversed. */
template <ByValueType T>
void StoreByValue(u8* base, u32 address, const T& value) {
  u8* destination = rex::memory::GuestPtr<u8*>(base, address);
  if constexpr (std::is_same_v<std::remove_cvref_t<decltype(value.value)>, PPCVRegister>) {
    for (size_t i = 0; i < sizeof(PPCVRegister); ++i) {
      destination[sizeof(PPCVRegister) - 1 - i] = value.value.u8[i];
    }
  } else {
    std::memcpy(destination, &value.value, sizeof(value.value));
  }
}

/**
 * Packs a structure of at most 8 bytes into the register image a function returns in r3.
 *
 * @return The register value, right justified when the size is a power of 2 under 8, else left
 *         justified.
 */
template <ByValueType T>
u64 ByValueToWord(const T& value) {
  constexpr size_t kSize = kByValueSize<T>;
  u8 image[sizeof(u64)]{};
  std::memcpy(image + (IsRightJustified(kSize) ? sizeof(u64) - kSize : 0), &value.value, kSize);
  u64 word = 0;
  for (const u8 byte : image) {
    word = (word << 8) | byte;
  }
  return word;
}

/** Unpacks a structure of at most 8 bytes from the register image a function returns in r3. */
template <ByValueType T>
T ByValueFromWord(u64 word) {
  constexpr size_t kSize = kByValueSize<T>;
  u8 image[sizeof(u64)]{};
  for (size_t b = 0; b < sizeof(u64); ++b) {
    image[b] = static_cast<u8>(word >> (56 - 8 * b));
  }
  T result{};
  std::memcpy(&result.value, image + (IsRightJustified(kSize) ? sizeof(u64) - kSize : 0), kSize);
  return result;
}

/** Reads a structure from guest memory in guest layout, a vector byte reversed. */
template <ByValueType T>
T LoadByValue(u8* base, u32 address) {
  const u8* source = rex::memory::GuestPtr<const u8*>(base, address);
  T result{};
  if constexpr (std::is_same_v<std::remove_cvref_t<decltype(result.value)>, PPCVRegister>) {
    for (size_t i = 0; i < sizeof(PPCVRegister); ++i) {
      result.value.u8[i] = source[sizeof(PPCVRegister) - 1 - i];
    }
  } else {
    std::memcpy(&result.value, source, sizeof(result.value));
  }
  return result;
}

/**
 * Puts the return value of a native function where its guest caller expects it.
 *
 * @param hidden_pointer The guest address a hidden return is stored at, unused by other types.
 */
template <typename RetT>
void StoreHostResult(PPCContext& ctx, [[maybe_unused]] u8* base,
                     [[maybe_unused]] u32 hidden_pointer, const RetT& value) {
  if constexpr (BigEndianType<RetT>) {
    StoreHostResult(ctx, base, hidden_pointer, value.Get());
  } else if constexpr (FloatType<RetT>) {
    ctx.f1.f64 = value;
  } else if constexpr (VectorType<RetT>) {
    ctx.v1 = value;
  } else if constexpr (HiddenReturnType<RetT>) {
    StoreByValue(base, hidden_pointer, value);
    ctx.r3.u64 = hidden_pointer;
  } else if constexpr (ByValueType<RetT>) {
    ctx.r3.u64 = ByValueToWord(value);
  } else {
    ctx.r3.u64 = detail::ToRegister(base, value);
  }
}

namespace detail {

/** Throws ThreadStop when the thread that owns the register file was asked to stop. */
inline void ThrowIfStopRequested(const PPCContext& ctx) {
  const std::atomic<bool>* flag = ctx.stop_requested;
  if (flag != nullptr && flag->load(std::memory_order_acquire)) {
    throw rex::ThreadStop{};
  }
}

/** Stores the result of a native function for its guest caller. */
template <typename R>
class ResultWriter {
 public:
  /** Keeps the address of a hidden return, because the native function may change r3. */
  ResultWriter(PPCContext& ctx, u8* base) : ctx_(ctx), base_(base), hidden_pointer_(ctx.r3.u32) {}

  /** Runs a callable that returns R and stores what it returns. */
  template <typename Run>
  void StoreResultOf(const Run& run) const {
    const R result = run();
    // Keeps the writes of the function to the register file ahead of the result.
    asm volatile("" ::: "memory");
    StoreHostResult(ctx_, base_, hidden_pointer_, result);
  }

 private:
  PPCContext& ctx_;
  u8* base_;
  u32 hidden_pointer_;
};

/** Leaves the result registers alone for a function that returns nothing. */
template <>
class ResultWriter<void> {
 public:
  ResultWriter(PPCContext&, u8*) {}

  template <typename Run>
  void StoreResultOf(const Run& run) const {
    run();
  }
};

/**
 * Calls a native function with each parameter read from its place, and stores the result.
 *
 * @tparam Func The native function.
 * @param signature Func again, which gives the types.
 */
template <auto Func, typename R, typename... Params, size_t... I>
void CallNative(PPCContext& ctx, [[maybe_unused]] u8* base,
                [[maybe_unused]] R (*signature)(Params...), std::index_sequence<I...>) {
  [[maybe_unused]] static constexpr auto kPlaces = PlaceFunctionArgs<Func>();
  ResultWriter<R>(ctx, base).StoreResultOf([&]() -> R {
    return Func(ArgTranslator::GetValue<std::remove_cvref_t<Params>>(ctx, base, kPlaces[I])...);
  });
}

}  // namespace detail

/**
 * Runs a native function as a recompiled one, with its arguments and result in the register file.
 *
 * Never inlined. The native function can reach the same register file through the thread state, so
 * a caller must not keep register values it read before the call.
 *
 * @tparam Func The native function.
 * @tparam StopAtEntry Whether a stop request keeps the function from running. A request throws
 *         after the function in both cases.
 */
template <auto Func, bool StopAtEntry = true>
__attribute__((noinline)) void GuestToHostThunk(PPCContext& ctx, u8* base) {
  detail::CheckHookContext(ctx, __PRETTY_FUNCTION__);
  if constexpr (StopAtEntry) {
    detail::ThrowIfStopRequested(ctx);
  }
#if !REX_PLATFORM_WIN32
  const rex::platform::HostCallDepth host_call_depth;
#endif

  detail::CallNative<Func>(ctx, base, Func,
                           std::make_index_sequence<PlaceFunctionArgs<Func>().size()>{});
  detail::ThrowIfStopRequested(ctx);
}

/** Bytes under r1 a leaf guest function may use without moving r1. */
inline constexpr u32 kRedZone = 1344;

/** Minimum frame of a guest function that calls others, 10 double words. */
inline constexpr u32 kLinkageSize = 0x50;

/** Return address a call from host code leaves in lr. */
inline constexpr u32 kHostReturnAddress = 0xBCBCBCBC;

/** Returns the stack limit of the running thread, 0 when r13 is unset. */
inline u32 GetStackLimit(PPCContext& ctx, u8* base) {
  if (ctx.r13.u32 == 0)
    return 0;
  u32 raw;
  std::memcpy(&raw, rex::memory::GuestPtr(base, ctx.r13.u32 + 0x74), sizeof(raw));
  return std::byteswap(raw);
}

/**
 * Aborts when a new r1 would fall below the stack limit of the thread.
 *
 * @param ctx The register file, r1 still at its current value.
 * @param new_r1 The r1 the caller is about to set.
 */
inline void stack_bounds_check(PPCContext& ctx, u8* base, u32 new_r1) {
  const u32 limit = GetStackLimit(ctx, base);
  if (limit == 0) {
    return;
  }
  const u32 stack_base = *rex::memory::GuestPtr<be_u32*>(base, ctx.r13.u32 + 0x70);
  if (ctx.r1.u32 > limit && ctx.r1.u32 <= stack_base) {
    REXCPU_CHECK(new_r1 > limit, "PPC stack overflow, r1 ({:#x}) below stack_end_ptr ({:#x})",
                 new_r1, limit);
  }
}

/**
 * Returns a 16 byte aligned r1 under the current one, aborting on a wrap or a stack limit crossing.
 *
 * @param base The guest memory base, null when no thread state is bound.
 * @param size The bytes the frame needs.
 */
inline u32 FrameBelow(PPCContext& ctx, u8* base, u32 size) {
  const u32 r1 = ctx.r1.u32;
  REXCPU_CHECK(size <= r1, "PPC stack underflow, r1 ({:#x}) below a {:#x} byte frame", r1, size);
  const u32 new_r1 = (r1 - size) & ~0xFu;
  if (base) {
    stack_bounds_check(ctx, base, new_r1);
  }
  return new_r1;
}

/**
 * Opens a call frame under r1 for a call from host code into recompiled code.
 *
 * @param stack_bytes The stack argument bytes the call needs.
 * @return The caller's r1.
 */
inline u32 OpenCallFrame(PPCContext& ctx, u8* base, u32 stack_bytes) {
  const u32 caller_r1 = ctx.r1.u32;
  ctx.r1.u64 = FrameBelow(ctx, base, kLinkageSize + stack_bytes);
  *rex::memory::GuestPtr<be_u32*>(base, ctx.r1.u32) = caller_r1;
  ctx.lr = kHostReturnAddress;
  return caller_r1;
}

/**
 * Returns the stack argument bytes a call with these argument types needs. The count is 8 bytes per
 * argument slot past slot 8.
 */
template <typename... Args>
constexpr u32 GetStackArgumentBytes() {
  u32 end = 0;
  for (const ArgPlace& place : PlaceArgs<Args...>()) {
    end = std::max(end, place.slot + place.slots);
  }
  return end > 8 ? (end - 8) * 8 : 0;
}

/**
 * Returns the call frame bytes the result of a hidden return call needs, 0 when R is not returned
 * through a pointer.
 */
template <typename R>
constexpr u32 HiddenReturnBytes() {
  if constexpr (HiddenReturnType<R>) {
    return (static_cast<u32>(kByValueSize<R>) + 15) & ~15u;
  } else {
    return 0;
  }
}

/**
 * Converts the result registers of a guest function to a native return value.
 *
 * @param result_storage The guest address of the hidden return storage, unused by other types.
 */
template <typename R>
R LoadGuestResult([[maybe_unused]] u8* base, [[maybe_unused]] const PPCRegister& r3,
                  [[maybe_unused]] const PPCRegister& f1, [[maybe_unused]] const PPCVRegister& v1,
                  [[maybe_unused]] u32 result_storage) {
  if constexpr (std::is_void_v<R>) {
    return;
  } else if constexpr (BigEndianType<R>) {
    return R(LoadGuestResult<typename R::value_type>(base, r3, f1, v1, result_storage));
  } else if constexpr (FloatType<R>) {
    return static_cast<R>(f1.f64);
  } else if constexpr (VectorType<R>) {
    return v1;
  } else if constexpr (HiddenReturnType<R>) {
    return LoadByValue<R>(base, result_storage);
  } else if constexpr (ByValueType<R>) {
    return ByValueFromWord<R>(r3.u64);
  } else if constexpr (std::is_pointer_v<R>) {
    return ArgTranslator::GetPointerValue<R>(r3.u64, base);
  } else if constexpr (MappedPtrType<R>) {
    return ArgTranslator::GetMappedPointerValue<R>(r3.u64, base);
  } else {
    return static_cast<R>(r3.u64);
  }
}

/**
 * Calls a recompiled function from native code on an existing register file.
 *
 * Every register keeps its value across the call except fpscr, which stays as the function left it.
 * An exception out of the function leaves the register file as it was at the throw.
 *
 * @tparam R The return type.
 * @param fn The recompiled function.
 * @param args The arguments, whose types give their places.
 */
template <typename R, typename... Args>
R Call(PPCContext& ctx, u8* base, PPCFunc& fn, Args... args) {
  const PPCContext caller = ctx;
  u32 result_storage = 0;
  if constexpr (HiddenReturnType<R>) {
    // From r1 up the frame holds the linkage area, the stack arguments and the result.
    constexpr u32 kArgumentBytes = (GetStackArgumentBytes<u32, Args...>() + 15) & ~15u;
    OpenCallFrame(ctx, base, kArgumentBytes + HiddenReturnBytes<R>());
    result_storage = ctx.r1.u32 + kLinkageSize + kArgumentBytes;
    TranslateArgsToGuest(ctx, base, std::tuple<u32, Args...>(result_storage, args...));
  } else {
    constexpr u32 kArgumentBytes = (GetStackArgumentBytes<Args...>() + 15) & ~15u;
    OpenCallFrame(ctx, base, kArgumentBytes);
    TranslateArgsToGuest(ctx, base, std::tuple<Args...>(args...));
  }

  fn(ctx, base);

  const PPCRegister r3 = ctx.r3;
  const PPCRegister f1 = ctx.f1;
  const PPCVRegister v1 = ctx.v1;
  const PPCFPSCRRegister fpscr = ctx.fpscr;
  ctx = caller;
  ctx.fpscr = fpscr;
  return LoadGuestResult<R>(base, r3, f1, v1, result_storage);
}

/**
 * Calls a recompiled function on the registers of the calling thread, which must have a thread
 * state.
 *
 * @tparam Result The type the result registers convert to.
 * @param entry The recompiled function, not null.
 * @param values The arguments, whose types give their places.
 */
template <typename Result, typename... Values>
Result HostToGuestCall(PPCFunc* entry, Values... values) {
  REX_ASSERT(entry != nullptr, "A guest call needs a function");
  const auto [registers, memory] = GetBoundThread();
  REX_ASSERT(registers != nullptr, "A guest call needs a thread with a register file");
  return Call<Result>(*registers, memory, *entry, values...);
}

}  // namespace rex::ppc

/** Size of the loaded image name buffer, 255 characters plus NUL. */
constexpr size_t kExLoadedImageNameSize = 255 + 1;

namespace rex::ppc {

/** Typed callable for a recompiled function. */
template <typename S>
struct ImportFunction;

/** Typed callable for the signature R(Args...). */
template <typename R, typename... Args>
struct ImportFunction<R(Args...)> {
  PPCFunc& fn;

  /** Calls the function on a given context. */
  R operator()(PPCContext& ctx, u8* base, Args... args) const {
    return Call<R>(ctx, base, fn, args...);
  }

  /** Calls the function on the current thread's context. */
  R operator()(Args... args) const {
    const BoundThread bound = GetBoundThread();
    return Call<R>(*bound.ctx, bound.base, fn, args...);
  }
};

}  // namespace rex::ppc
