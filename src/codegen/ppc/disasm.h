/**
 * @file        codegen/ppc/disasm.h
 *
 * @copyright   Copyright (c) 2026 Tom Clay <tomc@tctechstuff.com>
 *              All rights reserved.
 *
 * @license     BSD 3-Clause License
 *              See LICENSE file in the project root for full license text.
 */

#pragma once

#include <cstddef>

#include <ppc_decoder.h>

#include <rex/types.h>

namespace rex::codegen::detail {

/**
 * Decodes one big endian instruction.
 *
 * @param out Receives the decoded instruction. Its opcode is null for an unknown word.
 * @return The bytes decoded: 4, or 0 when size is out of range
 */
int Disassemble(const void* code, size_t size, u64 base, ppc_insn& out);

inline int Disassemble(const void* code, u64 base, ppc_insn& out) {
  return Disassemble(code, 4, base, out);
}

int Disassemble(const void* code, u64 base, ppc_insn* out, size_t nOut);

}  // namespace rex::codegen::detail
