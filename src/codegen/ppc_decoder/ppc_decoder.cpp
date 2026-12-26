/**
 * @file        codegen/ppc_decoder/ppc_decoder.cpp
 * @brief       PowerPC (Xenon) instruction decoder: the instruction table and its interpreter
 *
 * @copyright   Copyright (c) 2026 The Return to Albion contributors
 *              All rights reserved.
 *
 *              Base opcodes derived from Xenia's PowerPC instruction tables:
 *              Copyright (c) 2015, Ben Vanik. All rights reserved.
 *
 * @license     BSD 3-Clause License
 *              See LICENSE in this folder for full license text.
 */

#include "ppc_decoder.h"

#include <array>
#include <bit>
#include <charconv>
#include <cstddef>
#include <iterator>

namespace {

//=============================================================================
// Operands
//=============================================================================

/// How an operand value is written
enum class Style : uint8_t {
  kNumber,   // -4
  kGpr,      // r3
  kGprOr0,   // r3, but 0 for register 0 (the ISA reads "no register" there)
  kBase,     // (r3) straight after the displacement, (0) for register 0
  kFpr,      // f3
  kVector,   // v3
  kCrField,  // cr3
  kCrBit,    // 4*cr3+eq
  kTarget,   // 0x82000000
};

enum Flags : uint8_t {
  kPlain = 0,
  kSigned = 1,
  kTimes4 = 2,    // the field counts words
  kOptional = 4,  // not written when zero; its slot stays
};

/// A run of bits: right shift, then width
struct Bits {
  uint8_t shift;
  uint8_t width;
};

/// An operand is up to three runs of bits, the least significant first.
struct Operand {
  Style style;
  uint8_t flags;
  Bits parts[3];
};

// General registers
constexpr Operand RT{Style::kGpr, kPlain, {{21, 5}}};
constexpr Operand RA{Style::kGpr, kPlain, {{16, 5}}};
constexpr Operand RB{Style::kGpr, kPlain, {{11, 5}}};
constexpr Operand RA0{Style::kGprOr0, kPlain, {{16, 5}}};
constexpr Operand BASE{Style::kBase, kPlain, {{16, 5}}};
// Floating point registers
constexpr Operand FT{Style::kFpr, kPlain, {{21, 5}}};
constexpr Operand FA{Style::kFpr, kPlain, {{16, 5}}};
constexpr Operand FB{Style::kFpr, kPlain, {{11, 5}}};
constexpr Operand FC{Style::kFpr, kPlain, {{6, 5}}};
// Vector registers: AltiVec has 32, VMX128 has 128 and scatters the upper bits
constexpr Operand VD{Style::kVector, kPlain, {{21, 5}}};
constexpr Operand VA{Style::kVector, kPlain, {{16, 5}}};
constexpr Operand VB{Style::kVector, kPlain, {{11, 5}}};
constexpr Operand VC{Style::kVector, kPlain, {{6, 5}}};
constexpr Operand XD{Style::kVector, kPlain, {{21, 5}, {2, 2}}};
constexpr Operand XA{Style::kVector, kPlain, {{16, 5}, {5, 1}, {10, 1}}};
constexpr Operand XB{Style::kVector, kPlain, {{11, 5}, {0, 2}}};
constexpr Operand XC{Style::kVector, kPlain, {{6, 3}}};
// Condition register
constexpr Operand CRD{Style::kCrField, kPlain, {{23, 3}}};
constexpr Operand CRS{Style::kCrField, kPlain, {{18, 3}}};
constexpr Operand CRD_OPT{Style::kCrField, kOptional, {{23, 3}}};
constexpr Operand CRS_OPT{Style::kCrField, kOptional, {{18, 3}}};
constexpr Operand BT{Style::kCrBit, kPlain, {{21, 5}}};
constexpr Operand BA{Style::kCrBit, kPlain, {{16, 5}}};
constexpr Operand BB{Style::kCrBit, kPlain, {{11, 5}}};
constexpr Operand CRMASK{Style::kNumber, kPlain, {{12, 8}}};
// Immediates and displacements
constexpr Operand SI{Style::kNumber, kSigned, {{0, 16}}};
constexpr Operand UI{Style::kNumber, kPlain, {{0, 16}}};
constexpr Operand DS{Style::kNumber, kSigned | kTimes4, {{2, 14}}};
constexpr Operand BD{Style::kTarget, kSigned | kTimes4, {{2, 14}}};
constexpr Operand LI{Style::kTarget, kSigned | kTimes4, {{2, 24}}};
// Shifts and masks; the 64-bit forms carry their top bit apart
constexpr Operand SH{Style::kNumber, kPlain, {{11, 5}}};
constexpr Operand MB{Style::kNumber, kPlain, {{6, 5}}};
constexpr Operand ME{Style::kNumber, kPlain, {{1, 5}}};
constexpr Operand SH6{Style::kNumber, kPlain, {{11, 5}, {1, 1}}};
constexpr Operand MB6{Style::kNumber, kPlain, {{6, 5}, {5, 1}}};
// Plain numbers in the register fields
constexpr Operand N_T{Style::kNumber, kPlain, {{21, 5}}};
constexpr Operand N_A{Style::kNumber, kPlain, {{16, 5}}};
constexpr Operand S_A{Style::kNumber, kSigned, {{16, 5}}};
constexpr Operand HINT{Style::kNumber, kOptional, {{21, 5}}};
constexpr Operand L15{Style::kNumber, kOptional, {{16, 1}}};
// System
constexpr Operand SPR{Style::kNumber, kPlain, {{16, 5}, {11, 5}}};
constexpr Operand L10_OPT{Style::kNumber, kOptional, {{21, 1}}};
constexpr Operand SR{Style::kNumber, kPlain, {{16, 4}}};
constexpr Operand SYNC{Style::kNumber, kPlain, {{21, 2}}};
constexpr Operand L10{Style::kNumber, kPlain, {{21, 1}}};
constexpr Operand EH{Style::kNumber, kPlain, {{0, 1}}};
constexpr Operand STREAM{Style::kNumber, kPlain, {{21, 2}}};
constexpr Operand LEV{Style::kNumber, kOptional, {{5, 7}}};
constexpr Operand FLM{Style::kNumber, kPlain, {{17, 8}}};
constexpr Operand FL{Style::kNumber, kPlain, {{25, 1}}};
constexpr Operand FW{Style::kNumber, kPlain, {{16, 1}}};
constexpr Operand FIELD{Style::kNumber, kPlain, {{23, 3}}};
constexpr Operand FIMM{Style::kNumber, kPlain, {{12, 4}}};
// Vector immediates
constexpr Operand VSH{Style::kNumber, kPlain, {{6, 4}}};
constexpr Operand PERM{Style::kNumber, kPlain, {{16, 5}, {6, 3}}};
constexpr Operand D3D{Style::kNumber, kPlain, {{18, 3}}};
constexpr Operand PACK{Style::kNumber, kPlain, {{16, 2}}};
constexpr Operand ROT{Style::kNumber, kPlain, {{6, 2}}};

//=============================================================================
// Table row
//=============================================================================

/// What must hold besides the fixed bits
enum class When : uint8_t {
  kAlways,
  kSIsB,        // the fields at 21 and 11 are equal
  kAIsB,        // the fields at 16 and 11 are equal
  kAllEqual,    // all three are equal
  kOneCrField,  // the CR mask names exactly one field
};

struct Row {
  uint32_t match;
  uint32_t mask;
  ppc_opcode opcode;
  When when;
  const Operand* operands[5];
};

// Masks. A field the ISA reserves in some form is part of that form's mask, so that a word with
// bits there is unknown.
constexpr uint32_t kMajor = 0xFC000000;
constexpr uint32_t kFieldT = 0x03E00000;
constexpr uint32_t kFieldA = 0x001F0000;
constexpr uint32_t kFieldB = 0x0000F800;
constexpr uint32_t kD = kMajor;
constexpr uint32_t kDs = kMajor | 3;
constexpr uint32_t kX = kMajor | 0x7FF;
constexpr uint32_t kXNoB = kX | kFieldB;
constexpr uint32_t kXNoA = kX | kFieldA;
constexpr uint32_t kXNoT = kX | kFieldT;
constexpr uint32_t kXOnlyT = kX | kFieldA | kFieldB;
constexpr uint32_t kXOnlyB = kX | kFieldT | kFieldA;
constexpr uint32_t kExact = 0xFFFFFFFF;
constexpr uint32_t kA = kMajor | 0x3F;
constexpr uint32_t kMd = kMajor | 0x1D;     // rotates with an immediate 6-bit shift
constexpr uint32_t kMds = kMajor | 0x1F;    // rotates with a shift register
constexpr uint32_t kV = kMajor | 0x7FF;     // AltiVec, two sources
constexpr uint32_t kVa = kMajor | 0x3F;     // AltiVec, three sources
constexpr uint32_t kXMem = kMajor | 0x7F3;  // VMX128 loads and stores
constexpr uint32_t kX3 = kMajor | 0x3D0;    // VMX128, two sources
constexpr uint32_t kX2 = kMajor | 0x7F0;    // VMX128, one source

constexpr uint32_t BO(uint32_t value) {
  return value << 21;
}
constexpr uint32_t Spr(uint32_t number) {
  return (number & 31) << 16 | (number >> 5) << 11;
}

// clang-format off

#define WHEN(when, name, id, match, mask, ...) \
  {(match), (mask), {name, PPC_INST_##id}, When::when, {__VA_ARGS__}}
#define ROW(name, id, match, mask, ...) WHEN(kAlways, name, id, match, mask, __VA_ARGS__)
/// With and without the record bit; the mask must cover that bit
#define REC_WHEN(when, bit, name, id, match, mask, ...) \
  WHEN(when, name, id, match, mask, __VA_ARGS__), \
  WHEN(when, name ".", id, (match) | (bit), mask, __VA_ARGS__)
#define REC(name, id, match, mask, ...) REC_WHEN(kAlways, 1, name, id, match, mask, __VA_ARGS__)
/// Arithmetic: the overflow forms have no builder
#define ARITH(name, id, match, mask, ...) \
  REC(name, id, match, mask, __VA_ARGS__), \
  REC(name "o", NO_BUILDER, (match) | 0x400, mask, __VA_ARGS__)

/// Traps with a condition of their own name. x is empty or I for the immediate forms.
#define TRAP(p, P, x, X, match, mask, src) \
  ROW(p "lgt" x, P##LGT##X, (match) | BO(1),  (mask) | kFieldT, &RA, &src), \
  ROW(p "llt" x, P##LLT##X, (match) | BO(2),  (mask) | kFieldT, &RA, &src), \
  ROW(p "eq" x,  P##EQ##X,  (match) | BO(4),  (mask) | kFieldT, &RA, &src), \
  ROW(p "lge" x, P##LGE##X, (match) | BO(5),  (mask) | kFieldT, &RA, &src), \
  ROW(p "lle" x, P##LLE##X, (match) | BO(6),  (mask) | kFieldT, &RA, &src), \
  ROW(p "gt" x,  P##GT##X,  (match) | BO(8),  (mask) | kFieldT, &RA, &src), \
  ROW(p "ge" x,  P##GE##X,  (match) | BO(12), (mask) | kFieldT, &RA, &src), \
  ROW(p "lt" x,  P##LT##X,  (match) | BO(16), (mask) | kFieldT, &RA, &src), \
  ROW(p "le" x,  P##LE##X,  (match) | BO(20), (mask) | kFieldT, &RA, &src), \
  ROW(p "ne" x,  P##NE##X,  (match) | BO(24), (mask) | kFieldT, &RA, &src)

/// bc on one CR bit. The low two bits of BO are the static prediction.
#define BC_IF(name, id, bo, test) \
  ROW(name,     id, 0x40000000 | BO(bo)     | (test) << 16, 0xFFC30003, &CRS_OPT, &BD), \
  ROW(name "-", id, 0x40000000 | BO(bo + 2) | (test) << 16, 0xFFE30003, &CRS_OPT, &BD), \
  ROW(name "+", id, 0x40000000 | BO(bo + 3) | (test) << 16, 0xFFE30003, &CRS_OPT, &BD)
/// bclr or bcctr on one CR bit
#define BR_IF(name, id, match, bo, test) \
  ROW(name,     id, (match) | BO(bo)     | (test) << 16, 0xFFE3FFFF, &CRS_OPT), \
  ROW(name "-", id, (match) | BO(bo + 2) | (test) << 16, 0xFFE3FFFF, &CRS_OPT), \
  ROW(name "+", id, (match) | BO(bo + 1) | (test) << 16, 0xFFA3FFFF, &CRS_OPT)
/// bc and bclr that only count; the prediction is BO bits 0x9
#define BC_COUNT(name, id, bo) \
  ROW(name,     id, 0x40000000 | BO(bo),     0xFFDF0003, &BD), \
  ROW(name "-", id, 0x40000000 | BO(bo + 8), 0xFFFF0003, &BD), \
  ROW(name "+", id, 0x40000000 | BO(bo + 9), 0xFFFF0003, &BD)
#define BLR_COUNT(name, id, bo) \
  ROW(name,     id, 0x4C000020 | BO(bo),     kExact), \
  ROW(name "-", id, 0x4C000020 | BO(bo + 8), kExact), \
  ROW(name "+", id, 0x4C000020 | BO(bo + 1), 0xFEFFFFFF)
/// Any other valid BO, without a name for the condition. BO 21 to 23 and 28 to 31 do not exist.
#define BRANCH_BO16(name, match, mask, ...) \
  ROW(name, NO_BUILDER, (match) | BO(16), (mask) | BO(28), __VA_ARGS__), \
  ROW(name, NO_BUILDER, (match) | BO(20), (mask) | BO(31), __VA_ARGS__), \
  ROW(name, NO_BUILDER, (match) | BO(24), (mask) | BO(28), __VA_ARGS__)
#define BC_ANY(name, bits) \
  ROW(name, NO_BUILDER, 0x40000000 | (bits), kDs | BO(16), &N_T, &BA, &BD), \
  BRANCH_BO16(name, 0x40000000 | (bits), kDs, &N_T, &BA, &BD)
#define BR_ANY(name, match) \
  ROW(name, NO_BUILDER, (match),         0xFC00E7FF | BO(21), &N_T, &BA), \
  ROW(name, NO_BUILDER, (match) | BO(4), 0xFC00E7FF | BO(20), &N_T, &BA), \
  BRANCH_BO16(name, match, 0xFC00E7FF, &N_T, &BA)

/// Register plus displacement
#define MEM_D(name, id, match, reg) ROW(name, id, match, kD, &reg, &SI, &BASE)
#define MEM_DS(name, id, match) ROW(name, id, match, kDs, &RT, &DS, &BASE)
/// Register plus register
#define MEM_X(name, id, xo, reg) ROW(name, id, 0x7C000000 | (xo), kX, &reg, &RA0, &RB)
/// AltiVec loads and stores print r0 as it stands
#define MEM_V(name, id, xo) ROW(name, id, 0x7C000000 | (xo), kX, &VD, &RA, &RB)
#define MEM_X128(name, id, xo) ROW(name, id, 0x10000000 | (xo), kXMem, &XD, &RA, &RB)

// AltiVec: two sources, one source, three sources, compare
#define V2(name, id, xo) ROW(name, id, 0x10000000 | (xo), kV, &VD, &VA, &VB)
#define V1(name, id, xo) ROW(name, id, 0x10000000 | (xo), kV, &VD, &VB)
#define V1_IMM(name, id, xo) ROW(name, id, 0x10000000 | (xo), kV, &VD, &VB, &N_A)
#define V3(name, id, xo) ROW(name, id, 0x10000000 | (xo), kVa, &VD, &VA, &VB, &VC)
#define VCMP(name, id, xo) \
  REC_WHEN(kAlways, 0x400, name, id, 0x10000000 | (xo), kV, &VD, &VA, &VB)
// The same for VMX128, which spans majors 5 and 6
#define X2(name, id, match) ROW(name, id, match, kX3, &XD, &XA, &XB)
#define X1(name, id, match) ROW(name, id, match, kX2, &XD, &XB)
#define X1_IMM(name, id, match) ROW(name, id, match, kX2, &XD, &XB, &N_A)
#define XCMP(name, id, match) REC_WHEN(kAlways, 0x40, name, id, match, kX3, &XD, &XA, &XB)

//=============================================================================
// The instructions
//=============================================================================
// Grouped by major opcode, in ascending order. The first row that fits wins, so a simplified name
// stands before the instruction it abbreviates.

constexpr Row kRows[] = {
  // ---- 0
  ROW("attn", ATTN, 0x00000200, kX),

  // ---- 2, 3: trap immediate
  TRAP("td", TD, "i", I, 0x08000000, kD, SI),
  ROW("tdi", TDI, 0x08000000, kD, &N_T, &RA, &SI),
  TRAP("tw", TW, "i", I, 0x0C000000, kD, SI),
  ROW("twi", TWI, 0x0C000000, kD, &N_T, &RA, &SI),

  // ---- 4: AltiVec
  V2("vaddubm", VADDUBM, 0x000), V2("vadduhm", VADDUHM, 0x040), V2("vadduwm", VADDUWM, 0x080),
  V2("vaddubs", VADDUBS, 0x200), V2("vadduhs", VADDUHS, 0x240), V2("vadduws", VADDUWS, 0x280),
  V2("vaddsbs", VADDSBS, 0x300), V2("vaddshs", VADDSHS, 0x340), V2("vaddsws", VADDSWS, 0x380),
  V2("vsububm", VSUBUBM, 0x400), V2("vsubuhm", VSUBUHM, 0x440), V2("vsubuwm", VSUBUWM, 0x480),
  V2("vsububs", VSUBUBS, 0x600), V2("vsubuhs", VSUBUHS, 0x640), V2("vsubuws", VSUBUWS, 0x680),
  V2("vsubsbs", VSUBSBS, 0x700), V2("vsubshs", VSUBSHS, 0x740), V2("vsubsws", VSUBSWS, 0x780),
  V2("vaddcuw", NO_BUILDER, 0x180), V2("vsubcuw", NO_BUILDER, 0x580),
  V2("vmaxub", VMAXUB, 0x002), V2("vmaxuh", VMAXUH, 0x042), V2("vmaxuw", VMAXUW, 0x082),
  V2("vmaxsb", VMAXSB, 0x102), V2("vmaxsh", VMAXSH, 0x142), V2("vmaxsw", VMAXSW, 0x182),
  V2("vminub", VMINUB, 0x202), V2("vminuh", VMINUH, 0x242), V2("vminuw", VMINUW, 0x282),
  V2("vminsb", VMINSB, 0x302), V2("vminsh", VMINSH, 0x342), V2("vminsw", VMINSW, 0x382),
  V2("vavgub", VAVGUB, 0x402), V2("vavguh", VAVGUH, 0x442), V2("vavguw", NO_BUILDER, 0x482),
  V2("vavgsb", VAVGSB, 0x502), V2("vavgsh", VAVGSH, 0x542), V2("vavgsw", VAVGSW, 0x582),
  V2("vrlb", VRLB, 0x004), V2("vrlh", VRLH, 0x044), V2("vrlw", VRLW, 0x084),
  V2("vslb", VSLB, 0x104), V2("vslh", VSLH, 0x144), V2("vslw", VSLW, 0x184),
  V2("vsrb", VSRB, 0x204), V2("vsrh", VSRH, 0x244), V2("vsrw", VSRW, 0x284),
  V2("vsrab", VSRAB, 0x304), V2("vsrah", VSRAH, 0x344), V2("vsraw", VSRAW, 0x384),
  V2("vsl", VSL, 0x1C4), V2("vsr", VSR, 0x2C4), V2("vslo", VSLO, 0x40C), V2("vsro", VSRO, 0x44C),
  V2("vand", VAND, 0x404), V2("vandc", VANDC, 0x444), V2("vor", VOR, 0x484),
  V2("vxor", VXOR, 0x4C4), V2("vnor", VNOR, 0x504),
  V2("vmuloub", VMULOUB, 0x008), V2("vmulouh", VMULOUH, 0x048),
  V2("vmulosb", VMULOSB, 0x108), V2("vmulosh", VMULOSH, 0x148),
  V2("vmuleub", VMULEUB, 0x208), V2("vmuleuh", VMULEUH, 0x248),
  V2("vmulesb", VMULESB, 0x308), V2("vmulesh", VMULESH, 0x348),
  V2("vsum4ubs", VSUM4UBS, 0x608), V2("vsum4shs", VSUM4SHS, 0x648),
  V2("vsum2sws", VSUM2SWS, 0x688), V2("vsum4sbs", VSUM4SBS, 0x708),
  V2("vsumsws", VSUMSWS, 0x788),
  V2("vaddfp", VADDFP, 0x00A), V2("vsubfp", VSUBFP, 0x04A),
  V2("vmaxfp", VMAXFP, 0x40A), V2("vminfp", VMINFP, 0x44A),
  V1("vrefp", VREFP, 0x10A), V1("vrsqrtefp", VRSQRTEFP, 0x14A),
  V1("vexptefp", VEXPTEFP, 0x18A), V1("vlogefp", VLOGEFP, 0x1CA),
  V1("vrfin", VRFIN, 0x20A), V1("vrfiz", VRFIZ, 0x24A),
  V1("vrfip", VRFIP, 0x28A), V1("vrfim", VRFIM, 0x2CA),
  V1_IMM("vcfux", VCFUX, 0x30A), V1_IMM("vcfsx", VCFSX, 0x34A),
  V1_IMM("vctuxs", VCTUXS, 0x38A), V1_IMM("vctsxs", VCTSXS, 0x3CA),
  V2("vmrghb", VMRGHB, 0x00C), V2("vmrghh", VMRGHH, 0x04C), V2("vmrghw", VMRGHW, 0x08C),
  V2("vmrglb", VMRGLB, 0x10C), V2("vmrglh", VMRGLH, 0x14C), V2("vmrglw", VMRGLW, 0x18C),
  V1_IMM("vspltb", VSPLTB, 0x20C), V1_IMM("vsplth", VSPLTH, 0x24C),
  V1_IMM("vspltw", VSPLTW, 0x28C),
  ROW("vspltisb", VSPLTISB, 0x1000030C, kV, &VD, &S_A),
  ROW("vspltish", VSPLTISH, 0x1000034C, kV, &VD, &S_A),
  ROW("vspltisw", VSPLTISW, 0x1000038C, kV, &VD, &S_A),
  V2("vpkuhum", VPKUHUM, 0x00E), V2("vpkuwum", VPKUWUM, 0x04E),
  V2("vpkuhus", VPKUHUS, 0x08E), V2("vpkuwus", VPKUWUS, 0x0CE),
  V2("vpkshus", VPKSHUS, 0x10E), V2("vpkswus", VPKSWUS, 0x14E),
  V2("vpkshss", VPKSHSS, 0x18E), V2("vpkswss", VPKSWSS, 0x1CE),
  V2("vpkpx", VPKPX, 0x30E),
  V1("vupkhsb", VUPKHSB, 0x20E), V1("vupkhsh", VUPKHSH, 0x24E),
  V1("vupklsb", VUPKLSB, 0x28E), V1("vupklsh", VUPKLSH, 0x2CE),
  V1("vupkhpx", NO_BUILDER, 0x34E), V1("vupklpx", NO_BUILDER, 0x3CE),
  VCMP("vcmpequb", VCMPEQUB, 0x006), VCMP("vcmpequh", VCMPEQUH, 0x046),
  VCMP("vcmpequw", VCMPEQUW, 0x086), VCMP("vcmpeqfp", VCMPEQFP, 0x0C6),
  VCMP("vcmpgefp", VCMPGEFP, 0x1C6), VCMP("vcmpgtub", VCMPGTUB, 0x206),
  VCMP("vcmpgtuh", VCMPGTUH, 0x246), VCMP("vcmpgtuw", VCMPGTUW, 0x286),
  VCMP("vcmpgtfp", VCMPGTFP, 0x2C6), VCMP("vcmpgtsb", VCMPGTSB, 0x306),
  VCMP("vcmpgtsh", VCMPGTSH, 0x346), VCMP("vcmpgtsw", VCMPGTSW, 0x386),
  VCMP("vcmpbfp", VCMPBFP, 0x3C6),
  V3("vmhaddshs", VMHADDSHS, 0x20), V3("vmhraddshs", VMHRADDSHS, 0x21),
  V3("vmladduhm", VMLADDUHM, 0x22), V3("vmsumubm", VMSUMUBM, 0x24),
  V3("vmsummbm", VMSUMMBM, 0x25), V3("vmsumuhm", VMSUMUHM, 0x26),
  V3("vmsumuhs", VMSUMUHS, 0x27), V3("vmsumshm", VMSUMSHM, 0x28),
  V3("vmsumshs", VMSUMSHS, 0x29), V3("vsel", VSEL, 0x2A), V3("vperm", VPERM, 0x2B),
  ROW("vsldoi", VSLDOI, 0x1000002C, kVa, &VD, &VA, &VB, &VSH),
  ROW("vmaddfp", VMADDFP, 0x1000002E, kVa, &VD, &VA, &VC, &VB),
  ROW("vnmsubfp", VNMSUBFP, 0x1000002F, kVa, &VD, &VA, &VC, &VB),
  ROW("mfvscr", MFVSCR, 0x10000604, kV, &VD),
  ROW("mtvscr", MTVSCR, 0x10000644, kV, &VB),

  // ---- 4: VMX128 memory and shift
  MEM_X128("lvsl128", LVSL128, 0x003), MEM_X128("lvsr128", LVSR128, 0x043),
  MEM_X128("lvewx128", LVEWX128, 0x083), MEM_X128("lvx128", LVX128, 0x0C3),
  MEM_X128("stvewx128", STVEWX128, 0x183), MEM_X128("stvx128", STVX128, 0x1C3),
  MEM_X128("lvxl128", LVXL128, 0x2C3), MEM_X128("stvxl128", NO_BUILDER, 0x3C3),
  MEM_X128("lvlx128", LVLX128, 0x403), MEM_X128("lvrx128", LVRX128, 0x443),
  MEM_X128("stvlx128", STVLX128, 0x503), MEM_X128("stvrx128", STVRX128, 0x543),
  MEM_X128("lvlxl128", NO_BUILDER, 0x603), MEM_X128("lvrxl128", NO_BUILDER, 0x643),
  MEM_X128("stvlxl128", STVLXL128, 0x703), MEM_X128("stvrxl128", NO_BUILDER, 0x743),
  ROW("vsldoi128", VSLDOI128, 0x10000010, kMajor | 0x10, &XD, &XA, &XB, &VSH),

  // ---- 5: VMX128. The multiply-adds and vsel128 also read their destination.
  ROW("vperm128", VPERM128, 0x14000000, kMajor | 0x210, &XD, &XA, &XB, &XC),
  X2("vaddfp128", VADDFP128, 0x14000010), X2("vsubfp128", VSUBFP128, 0x14000050),
  X2("vmulfp128", VMULFP128, 0x14000090),
  ROW("vmaddfp128", VMADDFP128, 0x140000D0, kX3, &XD, &XA, &XB, &XD),
  ROW("vmaddcfp128", VMADDCFP128, 0x14000110, kX3, &XD, &XA, &XD, &XB),
  ROW("vnmsubfp128", VNMSUBFP128, 0x14000150, kX3, &XD, &XA, &XB, &XD),
  X2("vmsum3fp128", VMSUM3FP128, 0x14000190), X2("vmsum4fp128", VMSUM4FP128, 0x140001D0),
  X2("vpkshss128", VPKSHSS128, 0x14000200), X2("vpkshus128", VPKSHUS128, 0x14000240),
  X2("vpkswss128", VPKSWSS128, 0x14000280), X2("vpkswus128", VPKSWUS128, 0x140002C0),
  X2("vpkuhum128", VPKUHUM128, 0x14000300), X2("vpkuhus128", VPKUHUS128, 0x14000340),
  X2("vpkuwum128", VPKUWUM128, 0x14000380), X2("vpkuwus128", VPKUWUS128, 0x140003C0),
  X2("vand128", VAND128, 0x14000210), X2("vandc128", VANDC128, 0x14000250),
  X2("vnor128", VNOR128, 0x14000290), X2("vor128", VOR128, 0x140002D0),
  X2("vxor128", VXOR128, 0x14000310),
  ROW("vsel128", VSEL128, 0x14000350, kX3, &XD, &XA, &XB, &XD),
  X2("vslo128", VSLO128, 0x14000390), X2("vsro128", VSRO128, 0x140003D0),

  // ---- 6: VMX128
  XCMP("vcmpeqfp128", VCMPEQFP128, 0x18000000), XCMP("vcmpgefp128", VCMPGEFP128, 0x18000080),
  XCMP("vcmpgtfp128", VCMPGTFP128, 0x18000100), XCMP("vcmpbfp128", VCMPBFP128, 0x18000180),
  XCMP("vcmpequw128", VCMPEQUW128, 0x18000200),
  X2("vrlw128", VRLW128, 0x18000050), X2("vslw128", VSLW128, 0x180000D0),
  X2("vsraw128", VSRAW128, 0x18000150), X2("vsrw128", VSRW128, 0x180001D0),
  X2("vmaxfp128", VMAXFP128, 0x18000280), X2("vminfp128", VMINFP128, 0x180002C0),
  X2("vmrghw128", VMRGHW128, 0x18000300), X2("vmrglw128", VMRGLW128, 0x18000340),
  // The third operand tells byte from halfword elements; the dispatcher reads it.
  ROW("vupkhsb128", VUPKHSB128, 0x18000380, kX3, &XD, &XB, &XA),
  ROW("vupklsb128", VUPKLSB128, 0x180003C0, kX3, &XD, &XB, &XA),
  ROW("vpermwi128", VPERMWI128, 0x18000210, kMajor | 0x630, &XD, &XB, &PERM),
  X1_IMM("vcfpsxws128", VCFPSXWS128, 0x18000230), X1_IMM("vcfpuxws128", VCFPUXWS128, 0x18000270),
  X1_IMM("vcsxwfp128", VCSXWFP128, 0x180002B0), X1_IMM("vcuxwfp128", VCUXWFP128, 0x180002F0),
  X1("vrfim128", VRFIM128, 0x18000330), X1("vrfin128", VRFIN128, 0x18000370),
  X1("vrfip128", VRFIP128, 0x180003B0), X1("vrfiz128", VRFIZ128, 0x180003F0),
  ROW("vpkd3d128", VPKD3D128, 0x18000610, kMajor | 0x730, &XD, &XB, &D3D, &PACK, &ROT),
  X1("vrefp128", VREFP128, 0x18000630), X1("vrsqrtefp128", VRSQRTEFP128, 0x18000670),
  X1("vexptefp128", VEXPTEFP128, 0x180006B0), X1("vlogefp128", VLOGEFP128, 0x180006F0),
  ROW("vrlimi128", VRLIMI128, 0x18000710, kMajor | 0x730, &XD, &XB, &N_A, &ROT),
  X1_IMM("vspltw128", VSPLTW128, 0x18000730),
  ROW("vspltisw128", VSPLTISW128, 0x18000770, kX2, &XD, &S_A),
  X1_IMM("vupkd3d128", VUPKD3D128, 0x180007F0),

  // ---- 7 to 15: arithmetic and compare immediate. Bit 0x00200000 of a compare selects 64 bits.
  ROW("mulli", MULLI, 0x1C000000, kD, &RT, &RA, &SI),
  ROW("subfic", SUBFIC, 0x20000000, kD, &RT, &RA, &SI),
  ROW("cmplwi", CMPLWI, 0x28000000, kD | 0x00200000, &CRD_OPT, &RA, &UI),
  ROW("cmpldi", CMPLDI, 0x28200000, kD | 0x00200000, &CRD_OPT, &RA, &UI),
  ROW("cmpwi", CMPWI, 0x2C000000, kD | 0x00200000, &CRD_OPT, &RA, &SI),
  ROW("cmpdi", CMPDI, 0x2C200000, kD | 0x00200000, &CRD_OPT, &RA, &SI),
  ROW("addic", ADDIC, 0x30000000, kD, &RT, &RA, &SI),
  ROW("addic.", ADDIC, 0x34000000, kD, &RT, &RA, &SI),
  ROW("li", LI, 0x38000000, kD | kFieldA, &RT, &SI),
  ROW("addi", ADDI, 0x38000000, kD, &RT, &RA, &SI),
  ROW("lis", LIS, 0x3C000000, kD | kFieldA, &RT, &SI),
  ROW("addis", ADDIS, 0x3C000000, kD, &RT, &RA, &SI),

  // ---- 16: bc
  BC_IF("bge", BGE, 4, 0), BC_IF("ble", BLE, 4, 1), BC_IF("bne", BNE, 4, 2),
  BC_IF("bns", BNS, 4, 3),
  BC_IF("blt", BLT, 12, 0), BC_IF("bgt", BGT, 12, 1), BC_IF("beq", BEQ, 12, 2),
  BC_IF("bso", BSO, 12, 3),
  ROW("bdnzf", BDNZF, 0x40000000 | BO(0), kDs | BO(30), &BA, &BD),
  ROW("bdzf", BDZF, 0x40000000 | BO(2), kDs | BO(30), &BA, &BD),
  ROW("bdnzt", BDNZT, 0x40000000 | BO(8), kDs | BO(30), &BA, &BD),
  BC_COUNT("bdnz", BDNZ, 16), BC_COUNT("bdz", BDZ, 18),
  BC_ANY("bc", 0), BC_ANY("bcl", 1), BC_ANY("bca", 2), BC_ANY("bcla", 3),

  // ---- 17, 18
  ROW("sc", SC, 0x44000002, 0xFFFF0003, &LEV),
  ROW("b", B, 0x48000000, kDs, &LI), ROW("bl", BL, 0x48000001, kDs, &LI),
  ROW("ba", NO_BUILDER, 0x48000002, kDs, &LI), ROW("bla", NO_BUILDER, 0x48000003, kDs, &LI),

  // ---- 19: branch to register, condition register logic
  ROW("blr", BLR, 0x4E800020, kExact), ROW("blrl", BLRL, 0x4E800021, kExact),
  ROW("bctr", BCTR, 0x4E800420, kExact), ROW("bctrl", BCTRL, 0x4E800421, kExact),
  BR_IF("bgelr", BGELR, 0x4C000020, 4, 0), BR_IF("blelr", BLELR, 0x4C000020, 4, 1),
  BR_IF("bnelr", BNELR, 0x4C000020, 4, 2), BR_IF("bnslr", BNSLR, 0x4C000020, 4, 3),
  BR_IF("bltlr", BLTLR, 0x4C000020, 12, 0), BR_IF("bgtlr", BGTLR, 0x4C000020, 12, 1),
  BR_IF("beqlr", BEQLR, 0x4C000020, 12, 2), BR_IF("bsolr", BSOLR, 0x4C000020, 12, 3),
  BR_IF("bnectr", BNECTR, 0x4C000420, 4, 2),
  BLR_COUNT("bdnzlr", BDNZLR, 16), BLR_COUNT("bdzlr", BDZLR, 18),
  ROW("bclr", NO_BUILDER, 0x4C000020, kXNoB | BO(16), &N_T, &BA),
  ROW("bclrl", NO_BUILDER, 0x4C000021, kXNoB | BO(16), &N_T, &BA),
  BR_ANY("bclr", 0x4C000020), BR_ANY("bclrl", 0x4C000021),
  BR_ANY("bcctr", 0x4C000420), BR_ANY("bcctrl", 0x4C000421),
  ROW("mcrf", MCRF, 0x4C000000, 0xFC63FFFF, &CRD, &CRS),
  WHEN(kAIsB, "crnot", CRNOT, 0x4C000042, kX, &BT, &BA),
  ROW("crnor", CRNOR, 0x4C000042, kX, &BT, &BA, &BB),
  ROW("crandc", CRANDC, 0x4C000102, kX, &BT, &BA, &BB),
  WHEN(kAllEqual, "crclr", CRCLR, 0x4C000182, kX, &BT),
  ROW("crxor", CRXOR, 0x4C000182, kX, &BT, &BA, &BB),
  ROW("crnand", CRNAND, 0x4C0001C2, kX, &BT, &BA, &BB),
  ROW("crand", CRAND, 0x4C000202, kX, &BT, &BA, &BB),
  WHEN(kAllEqual, "crset", CRSET, 0x4C000242, kX, &BT),
  ROW("creqv", CREQV, 0x4C000242, kX, &BT, &BA, &BB),
  ROW("crorc", CRORC, 0x4C000342, kX, &BT, &BA, &BB),
  WHEN(kAIsB, "crmove", CRMOVE, 0x4C000382, kX, &BT, &BA),
  ROW("cror", CROR, 0x4C000382, kX, &BT, &BA, &BB),
  ROW("rfid", NO_BUILDER, 0x4C000024, kExact), ROW("rfi", NO_BUILDER, 0x4C000064, kExact),
  ROW("hrfid", NO_BUILDER, 0x4C000224, kExact), ROW("isync", NO_BUILDER, 0x4C00012C, kExact),

  // ---- 20 to 23: 32-bit rotates
  REC("rlwimi", RLWIMI, 0x50000000, kD | 1, &RA, &RT, &SH, &MB, &ME),
  REC("rotlwi", ROTLWI, 0x5400003E, kX, &RA, &RT, &SH),
  REC("clrlwi", CLRLWI, 0x5400003E, kD | kFieldB | 0x3F, &RA, &RT, &MB),
  REC("rlwinm", RLWINM, 0x54000000, kD | 1, &RA, &RT, &SH, &MB, &ME),
  REC("rotlw", ROTLW, 0x5C00003E, kX, &RA, &RT, &RB),
  REC("rlwnm", RLWNM, 0x5C000000, kD | 1, &RA, &RT, &RB, &MB, &ME),

  // ---- 24 to 29: logic immediate
  ROW("nop", NOP, 0x60000000, kExact),
  ROW("ori", ORI, 0x60000000, kD, &RA, &RT, &UI), ROW("oris", ORIS, 0x64000000, kD, &RA, &RT, &UI),
  ROW("xori", XORI, 0x68000000, kD, &RA, &RT, &UI),
  ROW("xoris", XORIS, 0x6C000000, kD, &RA, &RT, &UI),
  ROW("andi.", ANDI, 0x70000000, kD, &RA, &RT, &UI),
  ROW("andis.", ANDIS, 0x74000000, kD, &RA, &RT, &UI),

  // ---- 30: 64-bit rotates
  REC("rotldi", ROTLDI, 0x78000000, kMd | 0x7E0, &RA, &RT, &SH6),
  REC("clrldi", CLRLDI, 0x78000000, kMd | kFieldB | 2, &RA, &RT, &MB6),
  REC("rldicl", RLDICL, 0x78000000, kMd, &RA, &RT, &SH6, &MB6),
  REC("rldicr", RLDICR, 0x78000004, kMd, &RA, &RT, &SH6, &MB6),
  REC("rldic", RLDIC, 0x78000008, kMd, &RA, &RT, &SH6, &MB6),
  REC("rldimi", RLDIMI, 0x7800000C, kMd, &RA, &RT, &SH6, &MB6),
  REC("rotld", ROTLD, 0x78000010, kMds | 0x7E0, &RA, &RT, &RB),
  REC("rldcl", RLDCL, 0x78000010, kMds, &RA, &RT, &RB, &MB6),
  REC("rldcr", RLDCR, 0x78000012, kMds, &RA, &RT, &RB, &MB6),

  // ---- 31: arithmetic
  ARITH("add", ADD, 0x7C000214, kX, &RT, &RA, &RB),
  ARITH("addc", ADDC, 0x7C000014, kX, &RT, &RA, &RB),
  ARITH("adde", ADDE, 0x7C000114, kX, &RT, &RA, &RB),
  ARITH("addme", ADDME, 0x7C0001D4, kXNoB, &RT, &RA),
  ARITH("addze", ADDZE, 0x7C000194, kXNoB, &RT, &RA),
  ARITH("subf", SUBF, 0x7C000050, kX, &RT, &RA, &RB),
  ARITH("subfc", SUBFC, 0x7C000010, kX, &RT, &RA, &RB),
  ARITH("subfe", SUBFE, 0x7C000110, kX, &RT, &RA, &RB),
  ARITH("subfme", SUBFME, 0x7C0001D0, kXNoB, &RT, &RA),
  ARITH("subfze", SUBFZE, 0x7C000190, kXNoB, &RT, &RA),
  ARITH("neg", NEG, 0x7C0000D0, kXNoB, &RT, &RA),
  ARITH("mullw", MULLW, 0x7C0001D6, kX, &RT, &RA, &RB),
  ARITH("mulld", MULLD, 0x7C0001D2, kX, &RT, &RA, &RB),
  ARITH("divw", DIVW, 0x7C0003D6, kX, &RT, &RA, &RB),
  ARITH("divwu", DIVWU, 0x7C000396, kX, &RT, &RA, &RB),
  ARITH("divd", DIVD, 0x7C0003D2, kX, &RT, &RA, &RB),
  ARITH("divdu", DIVDU, 0x7C000392, kX, &RT, &RA, &RB),
  REC("mulhw", MULHW, 0x7C000096, kX, &RT, &RA, &RB),
  REC("mulhwu", MULHWU, 0x7C000016, kX, &RT, &RA, &RB),
  REC("mulhd", MULHD, 0x7C000092, kX, &RT, &RA, &RB),
  REC("mulhdu", MULHDU, 0x7C000012, kX, &RT, &RA, &RB),

  // ---- 31: compare and trap
  ROW("cmpw", CMPW, 0x7C000000, kX | 0x00600000, &CRD_OPT, &RA, &RB),
  ROW("cmpd", CMPD, 0x7C200000, kX | 0x00600000, &CRD_OPT, &RA, &RB),
  ROW("cmplw", CMPLW, 0x7C000040, kX | 0x00600000, &CRD_OPT, &RA, &RB),
  ROW("cmpld", CMPLD, 0x7C200040, kX | 0x00600000, &CRD_OPT, &RA, &RB),
  ROW("trap", NO_BUILDER, 0x7FE00008, kExact),
  TRAP("tw", TW, "", , 0x7C000008, kX, RB), ROW("tw", TW, 0x7C000008, kX, &N_T, &RA, &RB),
  TRAP("td", TD, "", , 0x7C000088, kX, RB), ROW("td", TD, 0x7C000088, kX, &N_T, &RA, &RB),

  // ---- 31: logic and shift. "or" of a register with itself is a thread priority hint.
  REC("and", AND, 0x7C000038, kX, &RA, &RT, &RB), REC("andc", ANDC, 0x7C000078, kX, &RA, &RT, &RB),
  REC("nand", NAND, 0x7C0003B8, kX, &RA, &RT, &RB),
  REC_WHEN(kSIsB, 1, "not", NOT, 0x7C0000F8, kX, &RA, &RT),
  REC("nor", NOR, 0x7C0000F8, kX, &RA, &RT, &RB),
  ROW("cctpl", CCTPL, 0x7C210B78, kExact), ROW("cctpm", CCTPM, 0x7C421378, kExact),
  ROW("cctph", CCTPH, 0x7C631B78, kExact), ROW("db8cyc", NO_BUILDER, 0x7F9CE378, kExact),
  ROW("db10cyc", NO_BUILDER, 0x7FBDEB78, kExact), ROW("db12cyc", NO_BUILDER, 0x7FDEF378, kExact),
  ROW("db16cyc", DB16CYC, 0x7FFFFB78, kExact),
  REC_WHEN(kSIsB, 1, "mr", MR, 0x7C000378, kX, &RA, &RT),
  REC("or", OR, 0x7C000378, kX, &RA, &RT, &RB),
  REC("orc", ORC, 0x7C000338, kX, &RA, &RT, &RB), REC("xor", XOR, 0x7C000278, kX, &RA, &RT, &RB),
  REC("eqv", EQV, 0x7C000238, kX, &RA, &RT, &RB),
  REC("cntlzw", CNTLZW, 0x7C000034, kXNoB, &RA, &RT),
  REC("cntlzd", CNTLZD, 0x7C000074, kXNoB, &RA, &RT),
  REC("extsb", EXTSB, 0x7C000774, kXNoB, &RA, &RT),
  REC("extsh", EXTSH, 0x7C000734, kXNoB, &RA, &RT),
  REC("extsw", EXTSW, 0x7C0007B4, kXNoB, &RA, &RT),
  ROW("popcntb", NO_BUILDER, 0x7C0000F4, kXNoB, &RA, &RT),
  REC("slw", SLW, 0x7C000030, kX, &RA, &RT, &RB), REC("sld", SLD, 0x7C000036, kX, &RA, &RT, &RB),
  REC("srw", SRW, 0x7C000430, kX, &RA, &RT, &RB), REC("srd", SRD, 0x7C000436, kX, &RA, &RT, &RB),
  REC("sraw", SRAW, 0x7C000630, kX, &RA, &RT, &RB),
  REC("srad", SRAD, 0x7C000634, kX, &RA, &RT, &RB),
  REC("srawi", SRAWI, 0x7C000670, kX, &RA, &RT, &SH),
  REC("sradi", SRADI, 0x7C000674, kX & ~2u, &RA, &RT, &SH6),

  // ---- 31: integer loads and stores
  MEM_X("lbzx", LBZX, 0x0AE, RT), MEM_X("lbzux", LBZUX, 0x0EE, RT), MEM_X("lhzx", LHZX, 0x22E, RT),
  MEM_X("lhzux", LHZUX, 0x26E, RT), MEM_X("lhax", LHAX, 0x2AE, RT),
  MEM_X("lhaux", LHAUX, 0x2EE, RT),
  MEM_X("lwzx", LWZX, 0x02E, RT), MEM_X("lwzux", LWZUX, 0x06E, RT), MEM_X("lwax", LWAX, 0x2AA, RT),
  MEM_X("lwaux", LWAUX, 0x2EA, RT), MEM_X("ldx", LDX, 0x02A, RT), MEM_X("ldux", LDUX, 0x06A, RT),
  MEM_X("lhbrx", LHBRX, 0x62C, RT), MEM_X("lwbrx", LWBRX, 0x42C, RT),
  MEM_X("ldbrx", NO_BUILDER, 0x428, RT), MEM_X("lwarx", LWARX, 0x028, RT),
  ROW("lwarx", LWARX, 0x7C000029, kX, &RT, &RA0, &RB, &EH), MEM_X("ldarx", LDARX, 0x0A8, RT),
  ROW("ldarx", LDARX, 0x7C0000A9, kX, &RT, &RA0, &RB, &EH),
  MEM_X("stbx", STBX, 0x1AE, RT), MEM_X("stbux", STBUX, 0x1EE, RT), MEM_X("sthx", STHX, 0x32E, RT),
  MEM_X("sthux", STHUX, 0x36E, RT), MEM_X("stwx", STWX, 0x12E, RT),
  MEM_X("stwux", STWUX, 0x16E, RT),
  MEM_X("stdx", STDX, 0x12A, RT), MEM_X("stdux", STDUX, 0x16A, RT),
  MEM_X("sthbrx", STHBRX, 0x72C, RT),
  MEM_X("stwbrx", STWBRX, 0x52C, RT), MEM_X("stdbrx", NO_BUILDER, 0x528, RT),
  MEM_X("stwcx.", STWCX, 0x12D, RT), MEM_X("stdcx.", STDCX, 0x1AD, RT),
  MEM_X("lswx", NO_BUILDER, 0x42A, RT), MEM_X("stswx", NO_BUILDER, 0x52A, RT),
  ROW("lswi", NO_BUILDER, 0x7C0004AA, kX, &RT, &RA0, &SH),
  ROW("stswi", NO_BUILDER, 0x7C0005AA, kX, &RT, &RA0, &SH),
  MEM_X("eciwx", NO_BUILDER, 0x26C, RT), MEM_X("ecowx", NO_BUILDER, 0x36C, RT),

  // ---- 31: floating point and vector loads and stores
  MEM_X("lfsx", LFSX, 0x42E, FT), MEM_X("lfsux", LFSUX, 0x46E, FT), MEM_X("lfdx", LFDX, 0x4AE, FT),
  MEM_X("lfdux", LFDUX, 0x4EE, FT), MEM_X("stfsx", STFSX, 0x52E, FT),
  MEM_X("stfsux", STFSUX, 0x56E, FT), MEM_X("stfdx", STFDX, 0x5AE, FT),
  MEM_X("stfdux", STFDUX, 0x5EE, FT), MEM_X("stfiwx", STFIWX, 0x7AE, FT),
  MEM_X("lfqx", NO_BUILDER, 0x62E, FT), MEM_X("lfqux", NO_BUILDER, 0x66E, FT),
  MEM_X("stfqx", NO_BUILDER, 0x72E, FT), MEM_X("stfqux", NO_BUILDER, 0x76E, FT),
  MEM_V("lvsl", LVSL, 0x00C), MEM_V("lvsr", LVSR, 0x04C), MEM_V("lvebx", LVEBX, 0x00E),
  MEM_V("lvehx", LVEHX, 0x04E), MEM_V("lvewx", LVEWX, 0x08E), MEM_V("lvx", LVX, 0x0CE),
  MEM_V("lvxl", LVXL, 0x2CE), MEM_V("stvebx", STVEBX, 0x10E), MEM_V("stvehx", STVEHX, 0x14E),
  MEM_V("stvewx", STVEWX, 0x18E), MEM_V("stvx", STVX, 0x1CE), MEM_V("stvxl", STVXL, 0x3CE),
  MEM_X("lvlx", LVLX, 0x40E, VD), MEM_X("lvrx", LVRX, 0x44E, VD),
  MEM_X("lvlxl", NO_BUILDER, 0x60E, VD), MEM_X("lvrxl", NO_BUILDER, 0x64E, VD),
  MEM_X("stvlx", STVLX, 0x50E, VD), MEM_X("stvrx", STVRX, 0x54E, VD),
  MEM_X("stvlxl", NO_BUILDER, 0x70E, VD), MEM_X("stvrxl", NO_BUILDER, 0x74E, VD),

  // ---- 31: cache and ordering
  ROW("dcbst", DCBST, 0x7C00006C, kXNoT, &RA, &RB),
  ROW("dcbi", NO_BUILDER, 0x7C0003AC, kXNoT, &RA, &RB),
  ROW("icbi", NO_BUILDER, 0x7C0007AC, kXNoT, &RA, &RB),
  ROW("dcbf", DCBF, 0x7C0000AC, kXNoT & ~BO(2), &RA, &RB),
  ROW("dcbfl", NO_BUILDER, 0x7C2000AC, kXNoT, &RA, &RB),
  ROW("dcbf", DCBF, 0x7C6000AC, kXNoT, &RA, &RB, &L10),
  ROW("dcbz", DCBZ, 0x7C0007EC, kXNoT, &RA, &RB), ROW("dcbzl", DCBZL, 0x7C2007EC, kXNoT, &RA, &RB),
  ROW("dcbt", DCBT, 0x7C00022C, kX, &HINT, &RA, &RB),
  ROW("dcbtst", DCBTST, 0x7C0001EC, kX, &HINT, &RA, &RB),
  ROW("sync", SYNC, 0x7C0004AC, kExact), ROW("lwsync", LWSYNC, 0x7C2004AC, kExact),
  ROW("ptesync", NO_BUILDER, 0x7C4004AC, kExact), ROW("sync", SYNC, 0x7C6004AC, kExact, &SYNC),
  ROW("eieio", EIEIO, 0x7C0006AC, kExact),
  ROW("dst", NO_BUILDER, 0x7C0002AC, 0xFE0007FE, &RA, &RB, &STREAM),
  ROW("dstt", NO_BUILDER, 0x7E0002AC, 0xFE0007FE, &RA, &RB, &STREAM),
  ROW("dstst", NO_BUILDER, 0x7C0002EC, 0xFE0007FE, &RA, &RB, &STREAM),
  ROW("dststt", NO_BUILDER, 0x7E0002EC, 0xFE0007FE, &RA, &RB, &STREAM),
  ROW("dss", NO_BUILDER, 0x7C00066C, 0xFE0007FE, &STREAM),
  ROW("dssall", NO_BUILDER, 0x7E00066C, 0xFE0007FE),

  // ---- 31: special registers
  ROW("mfxer", MFXER, 0x7C0002A6 | Spr(1), kXOnlyT, &RT),
  ROW("mflr", MFLR, 0x7C0002A6 | Spr(8), kXOnlyT, &RT),
  ROW("mfctr", MFCTR, 0x7C0002A6 | Spr(9), kXOnlyT, &RT),
  ROW("mfspr", NO_BUILDER, 0x7C0002A6, kX, &RT, &SPR),
  ROW("mtxer", MTXER, 0x7C0003A6 | Spr(1), kXOnlyT, &RT),
  ROW("mtlr", MTLR, 0x7C0003A6 | Spr(8), kXOnlyT, &RT),
  ROW("mtctr", MTCTR, 0x7C0003A6 | Spr(9), kXOnlyT, &RT),
  ROW("mtspr", NO_BUILDER, 0x7C0003A6, kX, &SPR, &RT),
  ROW("mftb", MFTB, 0x7C0002E6 | Spr(268), kXOnlyT, &RT),
  ROW("mftb", MFTB, 0x7C0002E6, kXOnlyT, &RT),
  ROW("mftb", MFTB, 0x7C0002E6, kX, &RT, &SPR),
  ROW("mfcr", MFCR, 0x7C000026, kXOnlyT, &RT),
  WHEN(kOneCrField, "mfocrf", MFOCRF, 0x7C100026, kX | 0x00100800, &RT, &CRMASK),
  ROW("mtcr", MTCR, 0x7C0FF120, kXOnlyT, &RT),
  ROW("mtcrf", MTCRF, 0x7C000120, kX | 0x00100800, &CRMASK, &RT),
  WHEN(kOneCrField, "mtocrf", MTOCRF, 0x7C100120, kX | 0x00100800, &CRMASK, &RT),
  ROW("mcrxr", NO_BUILDER, 0x7C000400, 0xFC7FFFFF, &CRD),
  ROW("mfmsr", MFMSR, 0x7C0000A6, kXOnlyT, &RT), ROW("mtmsr", NO_BUILDER, 0x7C000124, kXOnlyT, &RT),
  ROW("mtmsrd", MTMSRD, 0x7C000164, kXOnlyT & ~0x00010000u, &RT, &L15),

  // ---- 31: segments and translation
  ROW("mfsr", NO_BUILDER, 0x7C0004A6, kXNoB | 0x00100000, &RT, &SR),
  ROW("mtsr", NO_BUILDER, 0x7C0001A4, kXNoB | 0x00100000, &SR, &RT),
  ROW("mtsrd", NO_BUILDER, 0x7C0000A4, kXNoB | 0x00100000, &SR, &RT),
  ROW("mfsrin", NO_BUILDER, 0x7C000526, kXNoA, &RT, &RB),
  ROW("mtsrin", NO_BUILDER, 0x7C0001E4, kXNoA, &RT, &RB),
  ROW("mtsrdin", NO_BUILDER, 0x7C0000E4, kXNoA, &RT, &RB),
  ROW("slbmte", NO_BUILDER, 0x7C000324, kXNoA, &RT, &RB),
  ROW("slbmfev", NO_BUILDER, 0x7C0006A6, kXNoA, &RT, &RB),
  ROW("slbmfee", NO_BUILDER, 0x7C000726, kXNoA, &RT, &RB),
  ROW("slbie", NO_BUILDER, 0x7C000364, kXOnlyB, &RB),
  ROW("slbia", NO_BUILDER, 0x7C0003E4, kExact),
  ROW("tlbiel", NO_BUILDER, 0x7C000224, kXOnlyB & ~BO(1), &RB, &L10_OPT),
  ROW("tlbie", NO_BUILDER, 0x7C000264, kXOnlyB & ~BO(1), &RB, &L10_OPT),
  ROW("tlbia", NO_BUILDER, 0x7C0002E4, kExact), ROW("tlbsync", NO_BUILDER, 0x7C00046C, kExact),
  ROW("tlbld", NO_BUILDER, 0x7C0007A4, kXOnlyB, &RB),
  ROW("tlbli", NO_BUILDER, 0x7C0007E4, kXOnlyB, &RB),

  // ---- 32 to 58: loads and stores with a displacement
  MEM_D("lwz", LWZ, 0x80000000, RT), MEM_D("lwzu", LWZU, 0x84000000, RT),
  MEM_D("lbz", LBZ, 0x88000000, RT), MEM_D("lbzu", LBZU, 0x8C000000, RT),
  MEM_D("stw", STW, 0x90000000, RT), MEM_D("stwu", STWU, 0x94000000, RT),
  MEM_D("stb", STB, 0x98000000, RT), MEM_D("stbu", STBU, 0x9C000000, RT),
  MEM_D("lhz", LHZ, 0xA0000000, RT), MEM_D("lhzu", LHZU, 0xA4000000, RT),
  MEM_D("lha", LHA, 0xA8000000, RT), MEM_D("lhau", LHAU, 0xAC000000, RT),
  MEM_D("sth", STH, 0xB0000000, RT), MEM_D("sthu", STHU, 0xB4000000, RT),
  MEM_D("lmw", NO_BUILDER, 0xB8000000, RT), MEM_D("stmw", STMW, 0xBC000000, RT),
  MEM_D("lfs", LFS, 0xC0000000, FT), MEM_D("lfsu", LFSU, 0xC4000000, FT),
  MEM_D("lfd", LFD, 0xC8000000, FT), MEM_D("lfdu", LFDU, 0xCC000000, FT),
  MEM_D("stfs", STFS, 0xD0000000, FT), MEM_D("stfsu", STFSU, 0xD4000000, FT),
  MEM_D("stfd", STFD, 0xD8000000, FT), MEM_D("stfdu", STFDU, 0xDC000000, FT),
  MEM_D("lq", NO_BUILDER, 0xE0000000, RT), MEM_D("lfqu", NO_BUILDER, 0xE4000000, FT),
  MEM_DS("ld", LD, 0xE8000000), MEM_DS("ldu", LDU, 0xE8000001), MEM_DS("lwa", LWA, 0xE8000002),

  // ---- 59: single precision. The estimates may carry a precision bit.
  REC("fdivs", FDIVS, 0xEC000024, kX, &FT, &FA, &FB),
  REC("fsubs", FSUBS, 0xEC000028, kX, &FT, &FA, &FB),
  REC("fadds", FADDS, 0xEC00002A, kX, &FT, &FA, &FB),
  REC("fsqrts", FSQRTS, 0xEC00002C, kXNoA, &FT, &FB),
  REC("fres", FRES, 0xEC000030, kXNoA & ~0x00010000u, &FT, &FB, &L15),
  REC("frsqrtes", NO_BUILDER, 0xEC000034, kXNoA & ~0x00010000u, &FT, &FB, &L15),
  REC("fmuls", FMULS, 0xEC000032, kA | kFieldB, &FT, &FA, &FC),
  REC("fmsubs", FMSUBS, 0xEC000038, kA, &FT, &FA, &FC, &FB),
  REC("fmadds", FMADDS, 0xEC00003A, kA, &FT, &FA, &FC, &FB),
  REC("fnmsubs", FNMSUBS, 0xEC00003C, kA, &FT, &FA, &FC, &FB),
  REC("fnmadds", FNMADDS, 0xEC00003E, kA, &FT, &FA, &FC, &FB),

  // ---- 60 to 62
  MEM_D("stfq", NO_BUILDER, 0xF0000000, FT), MEM_D("stfqu", NO_BUILDER, 0xF4000000, FT),
  MEM_DS("std", STD, 0xF8000000), MEM_DS("stdu", STDU, 0xF8000001),
  MEM_DS("stq", NO_BUILDER, 0xF8000002),

  // ---- 63: double precision and the status register
  ROW("fcmpu", FCMPU, 0xFC000000, kX | 0x00600000, &CRD, &FA, &FB),
  ROW("fcmpo", FCMPO, 0xFC000040, kX | 0x00600000, &CRD, &FA, &FB),
  REC("fdiv", FDIV, 0xFC000024, kX, &FT, &FA, &FB),
  REC("fsub", FSUB, 0xFC000028, kX, &FT, &FA, &FB),
  REC("fadd", FADD, 0xFC00002A, kX, &FT, &FA, &FB),
  REC("fsqrt", FSQRT, 0xFC00002C, kXNoA, &FT, &FB),
  REC("fre", NO_BUILDER, 0xFC000030, kXNoA & ~0x00010000u, &FT, &FB, &L15),
  REC("frsqrte", FRSQRTE, 0xFC000034, kXNoA & ~0x00010000u, &FT, &FB, &L15),
  REC("fsel", FSEL, 0xFC00002E, kA, &FT, &FA, &FC, &FB),
  REC("fmul", FMUL, 0xFC000032, kA | kFieldB, &FT, &FA, &FC),
  REC("fmsub", FMSUB, 0xFC000038, kA, &FT, &FA, &FC, &FB),
  REC("fmadd", FMADD, 0xFC00003A, kA, &FT, &FA, &FC, &FB),
  REC("fnmsub", FNMSUB, 0xFC00003C, kA, &FT, &FA, &FC, &FB),
  REC("fnmadd", FNMADD, 0xFC00003E, kA, &FT, &FA, &FC, &FB),
  REC("fneg", FNEG, 0xFC000050, kXNoA, &FT, &FB), REC("fmr", FMR, 0xFC000090, kXNoA, &FT, &FB),
  REC("fnabs", FNABS, 0xFC000110, kXNoA, &FT, &FB), REC("fabs", FABS, 0xFC000210, kXNoA, &FT, &FB),
  REC("frsp", FRSP, 0xFC000018, kXNoA, &FT, &FB), REC("fctiw", FCTIW, 0xFC00001C, kXNoA, &FT, &FB),
  REC("fctiwz", FCTIWZ, 0xFC00001E, kXNoA, &FT, &FB),
  REC("fctid", FCTID, 0xFC00065C, kXNoA, &FT, &FB),
  REC("fctidz", FCTIDZ, 0xFC00065E, kXNoA, &FT, &FB),
  REC("fcfid", FCFID, 0xFC00069C, kXNoA, &FT, &FB),
  REC("frin", NO_BUILDER, 0xFC000310, kXNoA, &FT, &FB),
  REC("friz", NO_BUILDER, 0xFC000350, kXNoA, &FT, &FB),
  REC("frip", NO_BUILDER, 0xFC000390, kXNoA, &FT, &FB),
  REC("frim", NO_BUILDER, 0xFC0003D0, kXNoA, &FT, &FB),
  REC("mffs", MFFS, 0xFC00048E, kXOnlyT, &FT),
  REC("mtfsf", MTFSF, 0xFC00058E, kX | 0x02010000, &FLM, &FB),
  REC("mtfsf", MTFSF, 0xFC00058E, kX, &FLM, &FB, &FL, &FW),
  REC("mtfsfi", NO_BUILDER, 0xFC00010C, 0xFC7E0FFF, &FIELD, &FIMM, &L15),
  REC("mtfsb0", NO_BUILDER, 0xFC00008C, kXOnlyT, &N_T),
  REC("mtfsb1", NO_BUILDER, 0xFC00004C, kXOnlyT, &N_T),
  ROW("mcrfs", NO_BUILDER, 0xFC000080, 0xFC63FFFF, &CRD, &CRS),
};

// clang-format on

//=============================================================================
// Lookup
//=============================================================================

constexpr size_t kRowCount = std::size(kRows);

constexpr bool TableIsSound() {
  for (size_t i = 0; i < kRowCount; i++) {
    const Row& row = kRows[i];
    if ((row.mask & kMajor) != kMajor || (row.match & ~row.mask) != 0) {
      return false;
    }
    if (i > 0 && (kRows[i - 1].match >> 26) > (row.match >> 26)) {
      return false;
    }
  }
  return true;
}
static_assert(TableIsSound(), "rows must be sorted by major opcode and match only bits they test");

/// Index of the first row of each major opcode; entry 64 is the end of the table
constexpr std::array<uint16_t, 65> kFirstRow = [] {
  std::array<uint16_t, 65> first{};
  size_t row = 0;
  for (size_t major = 0; major < 64; major++) {
    first[major] = static_cast<uint16_t>(row);
    while (row < kRowCount && (kRows[row].match >> 26) == major) {
      row++;
    }
  }
  first[64] = static_cast<uint16_t>(row);
  return first;
}();

constexpr uint32_t Field(uint32_t word, Bits bits) {
  return (word >> bits.shift) & ((1u << bits.width) - 1);
}

bool Holds(When when, uint32_t word) {
  const uint32_t t = Field(word, {21, 5});
  const uint32_t a = Field(word, {16, 5});
  const uint32_t b = Field(word, {11, 5});
  switch (when) {
    case When::kAlways:
      return true;
    case When::kSIsB:
      return t == b;
    case When::kAIsB:
      return a == b;
    case When::kAllEqual:
      return t == a && a == b;
    case When::kOneCrField:
      return std::has_single_bit(Field(word, {12, 8}));
  }
  return false;
}

/// The first row that fits, or with an id the first of that instruction
const Row* FindRow(uint32_t word, int id = 0) {
  const uint32_t major = word >> 26;
  for (size_t i = kFirstRow[major]; i < kFirstRow[major + 1]; i++) {
    const Row& row = kRows[i];
    if ((word & row.mask) == row.match && (id == 0 || row.opcode.id == id) && Holds(row.when, word)) {
      return &row;
    }
  }
  return nullptr;
}

//=============================================================================
// Values and text
//=============================================================================

int64_t Extract(const Operand& operand, uint32_t word) {
  uint32_t value = 0;
  uint32_t width = 0;
  for (const Bits& part : operand.parts) {
    value |= Field(word, part) << width;
    width += part.width;
  }
  int64_t result = value;
  if ((operand.flags & kSigned) && (value >> (width - 1)) != 0) {
    result -= int64_t{1} << width;
  }
  return (operand.flags & kTimes4) ? result * 4 : result;
}

ppc_operand_kind KindOf(Style style) {
  switch (style) {
    case Style::kGpr:
      return PPC_OPERAND_GPR;
    case Style::kGprOr0:
    case Style::kBase:
      return PPC_OPERAND_GPR_OR_ZERO;
    case Style::kFpr:
      return PPC_OPERAND_FPR;
    case Style::kVector:
      return PPC_OPERAND_VR;
    default:
      return PPC_OPERAND_OTHER;
  }
}

/// Appends to op_str. Five operands of at most 20 characters always fit.
class Text {
 public:
  explicit Text(ppc_insn& insn) : pos_(insn.op_str), end_(std::end(insn.op_str) - 1) {}

  void Add(const char* text) {
    while (*text != '\0' && pos_ < end_) {
      *pos_++ = *text++;
    }
  }
  template <typename T>
  void Number(T value, int base = 10) {
    pos_ = std::to_chars(pos_, end_, value, base).ptr;
  }
  void Finish() { *pos_ = '\0'; }

 private:
  char* pos_;
  char* end_;
};

void Write(Text& text, Style style, int64_t value) {
  static constexpr const char* kBitNames[] = {"lt", "gt", "eq", "so"};
  switch (style) {
    case Style::kNumber:
      text.Number(value);
      break;
    case Style::kGpr:
      text.Add("r");
      text.Number(value);
      break;
    case Style::kGprOr0:
      text.Add(value != 0 ? "r" : "");
      text.Number(value);
      break;
    case Style::kBase:
      text.Add(value != 0 ? "(r" : "(");
      text.Number(value);
      text.Add(")");
      break;
    case Style::kFpr:
      text.Add("f");
      text.Number(value);
      break;
    case Style::kVector:
      text.Add("v");
      text.Number(value);
      break;
    case Style::kCrField:
      text.Add("cr");
      text.Number(value);
      break;
    case Style::kCrBit:
      if (value >= 4) {
        text.Add("4*cr");
        text.Number(value / 4);
        text.Add("+");
      }
      text.Add(kBitNames[value & 3]);
      break;
    case Style::kTarget:
      text.Add("0x");
      text.Number(static_cast<uint64_t>(value), 16);
      break;
  }
}

}  // namespace

void ppc_decode(uint32_t word, uint64_t address, ppc_insn& out) {
  const Row* row = FindRow(word);
  Text text(out);
  out.opcode = row != nullptr ? &row->opcode : nullptr;
  out.instruction = word;
  for (size_t slot = 0; slot < std::size(out.operands); slot++) {
    out.operands[slot] = 0;
    out.kinds[slot] = PPC_OPERAND_NONE;
  }

  if (row == nullptr) {
    text.Add(".long 0x");
    text.Number(word, 16);
    text.Finish();
    return;
  }

  bool first = true;
  for (size_t slot = 0; slot < std::size(row->operands) && row->operands[slot]; slot++) {
    const Operand& operand = *row->operands[slot];
    int64_t value = Extract(operand, word);
    if (operand.style == Style::kTarget) {
      const uint64_t target = static_cast<uint64_t>(value);
      value = static_cast<int64_t>(PPC_BA(word) ? target & 0xFFFFFFFF : address + target);
    }
    out.operands[slot] = static_cast<uint32_t>(value);
    out.kinds[slot] = KindOf(operand.style);
    if ((operand.flags & kOptional) && value == 0) {
      continue;
    }
    if (!first && operand.style != Style::kBase) {
      text.Add(",");
    }
    first = false;
    Write(text, operand.style, value);
  }
  text.Finish();
}

const ppc_opcode* ppc_identify(uint32_t word) {
  const Row* row = FindRow(word);
  return row != nullptr ? &row->opcode : nullptr;
}

bool ppc_decode_as(int id, ppc_insn& insn) {
  const Row* row = FindRow(insn.instruction, id);
  if (row == nullptr) {
    return false;
  }
  insn.opcode = &row->opcode;
  for (size_t slot = 0; slot < std::size(insn.operands); slot++) {
    const Operand* operand = slot < std::size(row->operands) ? row->operands[slot] : nullptr;
    insn.operands[slot] =
        operand != nullptr ? static_cast<uint32_t>(Extract(*operand, insn.instruction)) : 0;
    insn.kinds[slot] = operand != nullptr ? KindOf(operand->style) : PPC_OPERAND_NONE;
  }
  return true;
}
