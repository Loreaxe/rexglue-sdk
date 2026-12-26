#include "disasm.h"

#include <limits>

#include <rex/types.h>

namespace rex::codegen::detail {

int Disassemble(const void* code, size_t size, u64 base, ppc_insn& out) {
  if (size < 4 || size > static_cast<size_t>(std::numeric_limits<int>::max())) {
    return 0;
  }

  const auto* bytes = static_cast<const u8*>(code);
  const u32 word = static_cast<u32>(bytes[0]) << 24 | static_cast<u32>(bytes[1]) << 16 |
                   static_cast<u32>(bytes[2]) << 8 | static_cast<u32>(bytes[3]);
  ppc_decode(word, base, out);
  return 4;
}

int Disassemble(const void* code, u64 base, ppc_insn* out, size_t nOut) {
  for (size_t i = 0; i < nOut; i++) {
    Disassemble(static_cast<const u32*>(code) + i, base, out[i]);
  }
  return static_cast<int>(nOut) * 4;
}

}  // namespace rex::codegen::detail
