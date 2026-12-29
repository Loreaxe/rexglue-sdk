/**
 * @file        filesystem/pe_format.h
 * @brief       The parts of the PE file headers that the XEX loader reads
 *
 * Written from the PE format documentation of Microsoft,
 * https://learn.microsoft.com/windows/win32/debug/pe-format. Only the fields in use have a name.
 * The rest is held as unnamed bytes, and the asserts below check the documented offsets. The
 * headers are little endian, also in the image of a big endian title.
 *
 * @license     BSD 3-Clause License
 *              See LICENSE file in the project root for full license text.
 */

#pragma once

#include <array>
#include <cstddef>

#include <rex/types.h>

namespace rex::filesystem::pe {

inline constexpr u16 kDOSMagic = 0x5A4D;              /**< "MZ". */
inline constexpr u32 kPESignature = 0x00004550;       /**< "PE" and two zero bytes. */
inline constexpr u16 kMachinePowerPCBE = 0x01F2;      /**< Big endian PowerPC, as titles have it. */
inline constexpr u16 kFileIs32Bit = 0x0100;           /**< FileHeader::flags, 32 bit words. */
inline constexpr u16 kOptionalHeader32Magic = 0x010B; /**< PE32, not PE32+. */
inline constexpr u16 kSubsystemXbox = 14;
inline constexpr size_t kExceptionDirectory = 3; /**< Index of the exception (.pdata) table. */

/** The MS-DOS stub header at the start of the file. */
struct DOSHeader {
  u16 magic;
  u16 last_page_size; /**< Bytes used in the last 512 byte page of the stub. */
  std::array<u8, 56> stub_fields;
  u32 pe_offset; /**< File offset of PEHeaders. */
};
static_assert(sizeof(DOSHeader) == 64);
static_assert(offsetof(DOSHeader, pe_offset) == 0x3C);

/** The COFF file header. */
struct FileHeader {
  u16 machine;
  u16 section_count;
  u32 time_date_stamp; /**< Unix seconds. */
  std::array<u8, 8> symbol_table;
  u16 optional_header_size;
  u16 flags;
};
static_assert(sizeof(FileHeader) == 20);
static_assert(offsetof(FileHeader, optional_header_size) == 16);

/** Where a table is in the loaded image. */
struct DataDirectory {
  u32 rva;
  u32 size;
};
static_assert(sizeof(DataDirectory) == 8);

/** The PE32 optional header with all 16 data directories. */
struct OptionalHeader32 {
  u16 magic;
  std::array<u8, 26> code_fields;
  u32 image_base;
  std::array<u8, 28> version_fields;
  u32 headers_size; /**< Bytes of all headers, up to the first section. */
  std::array<u8, 4> checksum;
  u16 subsystem;
  std::array<u8, 26> memory_fields;
  std::array<DataDirectory, 16> directories;
};
static_assert(sizeof(OptionalHeader32) == 224);
static_assert(offsetof(OptionalHeader32, image_base) == 28);
static_assert(offsetof(OptionalHeader32, headers_size) == 60);
static_assert(offsetof(OptionalHeader32, subsystem) == 68);
static_assert(offsetof(OptionalHeader32, directories) == 96);

/** What DOSHeader::pe_offset leads to. The section headers follow. */
struct PEHeaders {
  u32 signature;
  FileHeader file;
  OptionalHeader32 optional;
};
static_assert(sizeof(PEHeaders) == 248);
static_assert(offsetof(PEHeaders, optional) == 24);

struct SectionHeader {
  std::array<char, 8> name; /**< Padded with zeros, no terminator when all 8 are used. */
  u32 virtual_size;
  u32 rva;
  u32 raw_size;
  u32 raw_offset;
  std::array<u8, 12> relocation_fields;
  u32 flags; /**< PESectionFlags. */
};
static_assert(sizeof(SectionHeader) == 40);
static_assert(offsetof(SectionHeader, raw_offset) == 20);
static_assert(offsetof(SectionHeader, flags) == 36);

}  // namespace rex::filesystem::pe
