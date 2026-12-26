#include "opcode.h"

#include <array>
#include <utility>

#include "disasm.h"

namespace rex::codegen::detail {

namespace {

/** Returns the ten bit extended opcode of an X, XL or XO form instruction. */
constexpr u32 ExtendedOpcode(u32 code) {
  return (code >> 1) & 0x3FF;
}

Opcode FromBranch(u32 code) {
  const bool link = PPC_BL(code) != 0;
  const bool absolute = PPC_BA(code) != 0;
  switch (PPC_OP(code)) {
    case 16:
      if (link) {
        return absolute ? Opcode::bcla : Opcode::bcl;
      }
      return absolute ? Opcode::bca : Opcode::bc;
    case 18:
      if (link) {
        return absolute ? Opcode::bla : Opcode::bl;
      }
      return absolute ? Opcode::ba : Opcode::b;
    case 19:
      if (ExtendedOpcode(code) == 16) {
        return link ? Opcode::bclrl : Opcode::bclr;
      }
      if (ExtendedOpcode(code) == 528) {
        return link ? Opcode::bcctrl : Opcode::bcctr;
      }
      return Opcode::kOther;
    default:
      return Opcode::kOther;
  }
}

Opcode FromPrimary31(u32 xop) {
  switch (xop) {
    case 4:
      return Opcode::tw;
    case 23:
      return Opcode::lwzx;
    case 24:
      return Opcode::slw;
    case 28:
      return Opcode::and_;
    case 40:
    case 552:
      return Opcode::subf;
    case 87:
      return Opcode::lbzx;
    case 266:
    case 778:
      return Opcode::add;
    case 279:
      return Opcode::lhzx;
    case 316:
      return Opcode::xor_;
    case 339:
      return Opcode::mfspr;
    case 444:
      return Opcode::or_;
    case 467:
      return Opcode::mtspr;
    case 536:
      return Opcode::srw;
    case 792:
      return Opcode::sraw;
    case 824:
      return Opcode::srawi;
    default:
      return Opcode::kOther;
  }
}

}  // namespace

namespace {
constexpr std::array<int, 22> kDroppedIDs = {
    PPC_INST_VMULOUB,    PPC_INST_VMULOUH,  PPC_INST_VMULOSB,  PPC_INST_VMULOSH,
    PPC_INST_VMULEUB,    PPC_INST_VMULEUH,  PPC_INST_VMULESB,  PPC_INST_VMULESH,
    PPC_INST_VMLADDUHM,  PPC_INST_VMSUMUBM, PPC_INST_VMSUMMBM, PPC_INST_VMSUMUHM,
    PPC_INST_VMSUMUHS,   PPC_INST_VMSUMSHM, PPC_INST_VMSUMSHS, PPC_INST_VMHADDSHS,
    PPC_INST_VMHRADDSHS, PPC_INST_VSUM4UBS, PPC_INST_VSUM4SBS, PPC_INST_VSUM4SHS,
    PPC_INST_VSUM2SWS,   PPC_INST_VSUMSWS};

/** Short forms with no builder of their own, each with the long form that translates it. */
constexpr std::array<std::pair<int, int>, 5> kLongForms = {{
    {PPC_INST_CRNOT, PPC_INST_CRNOR},
    {PPC_INST_CRCLR, PPC_INST_CRXOR},
    {PPC_INST_CRSET, PPC_INST_CREQV},
    {PPC_INST_CRMOVE, PPC_INST_CROR},
    {PPC_INST_ROTLD, PPC_INST_RLDCL},
}};
}  // namespace

void ExpandShortForm(ppc_insn& insn) {
  if (insn.opcode == nullptr) {
    return;
  }
  for (const auto& [short_id, long_id] : kLongForms) {
    if (insn.opcode->id == short_id) {
      ppc_decode_as(long_id, insn);
      return;
    }
  }
}

bool IsInvalidOnXenon(int id) {
  for (const int dropped : kDroppedIDs) {
    if (dropped == id) {
      return true;
    }
  }
  return false;
}

int ResolveID(const ppc_insn& insn) {
  if (insn.opcode == nullptr) {
    return 0;
  }
  const int id = insn.opcode->id;
  if (IsInvalidOnXenon(id)) {
    return 0;
  }
  if (id == PPC_INST_VUPKHSB128 && insn.operands[2] == 0x60) {
    return PPC_INST_VUPKHSH128;
  }
  if (id == PPC_INST_VUPKLSB128 && insn.operands[2] == 0x60) {
    return PPC_INST_VUPKLSH128;
  }
  return id;
}

Opcode LookupOpcode(u32 code) {
  const ppc_opcode* entry = ppc_identify(code);
  if (entry == nullptr || IsInvalidOnXenon(entry->id)) {
    return Opcode::kUnknown;
  }
  switch (entry->id) {
    case PPC_INST_NOP:
      return Opcode::nop;
    case PPC_INST_LI:
      return Opcode::li;
    case PPC_INST_LIS:
      return Opcode::lis;
    case PPC_INST_MR:
      return Opcode::mr;
    case PPC_INST_MFLR:
      return Opcode::mflr;
    case PPC_INST_MTLR:
      return Opcode::mtlr;
    case PPC_INST_MFCTR:
      return Opcode::mfctr;
    case PPC_INST_MTCTR:
      return Opcode::mtctr;
    case PPC_INST_SC:
      return Opcode::sc;
    default:
      break;
  }
  switch (PPC_OP(code)) {
    case 3:
      return Opcode::twi;
    case 10:
      return Opcode::cmpli;
    case 11:
      return Opcode::cmpi;
    case 14:
      return Opcode::addi;
    case 15:
      return Opcode::addis;
    case 16:
    case 18:
    case 19:
      return FromBranch(code);
    case 21:
      return Opcode::rlwinm;
    case 24:
      return Opcode::ori;
    case 31:
      return FromPrimary31(ExtendedOpcode(code));
    case 32:
      return Opcode::lwz;
    case 34:
      return Opcode::lbz;
    case 37:
      return Opcode::stwu;
    case 40:
      return Opcode::lhz;
    default:
      return Opcode::kOther;
  }
}

int LookupID(u32 code) {
  const ppc_opcode* entry = ppc_identify(code);
  if (entry == nullptr || IsInvalidOnXenon(entry->id)) {
    return 0;
  }
  if (entry->id == PPC_INST_VUPKHSB128 || entry->id == PPC_INST_VUPKLSB128) {
    ppc_insn insn;
    ppc_decode(code, 0, insn);
    return ResolveID(insn);
  }
  return entry->id;
}

}  // namespace rex::codegen::detail
