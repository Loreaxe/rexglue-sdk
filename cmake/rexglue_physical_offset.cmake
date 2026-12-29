# Decides how the 0xE0000000 view reaches physical memory from 0x1000. The memory mapping offset
# has to be a multiple of the MMU page size. A 4 KiB page host can map the offset. With larger pages
# the view has to start at physical 0, and recompiled code adds 0x1000 to each access. The second way
# works with every page size.
#
# Sets REX_PHYSICAL_OFFSET_IN_CODE_VALUE to 1 or 0 for the compile definition on rexbase.
#
# Windows maps the view through placeholders, which only need a page aligned offset. macOS on
# arm64 has 16 KiB pages, so it always adds the offset in code. Linux and Android on aarch64 run with
# 4 KiB or larger pages, so the option REX_PHYSICAL_OFFSET_IN_CODE is on there and one build serves
# both. Every other host maps.
set(_rex_offset_arm64 FALSE)
if (APPLE AND CMAKE_OSX_ARCHITECTURES)
  if ("arm64" IN_LIST CMAKE_OSX_ARCHITECTURES)
    set(_rex_offset_arm64 TRUE)
  endif ()
elseif (CMAKE_SYSTEM_PROCESSOR MATCHES "^(aarch64|ARM64|arm64)$")
  set(_rex_offset_arm64 TRUE)
endif ()

if (APPLE AND _rex_offset_arm64)
  set(REX_PHYSICAL_OFFSET_IN_CODE ON)
elseif (CMAKE_SYSTEM_NAME MATCHES "^(Linux|Android)$" AND _rex_offset_arm64)
  option(REX_PHYSICAL_OFFSET_IN_CODE
         "Add the 0x1000 offset of the 0xE0000000 view in code. OFF only runs with 4 KiB pages" ON
  )
else ()
  set(REX_PHYSICAL_OFFSET_IN_CODE OFF)
endif ()

if (REX_PHYSICAL_OFFSET_IN_CODE)
  set(REX_PHYSICAL_OFFSET_IN_CODE_VALUE 1)
else ()
  set(REX_PHYSICAL_OFFSET_IN_CODE_VALUE 0)
endif ()
