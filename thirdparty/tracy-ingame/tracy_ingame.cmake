# The parts of TracyClient that let a program record and read its own Tracy capture. Tracy's
# analysis Worker, which the profiler GUI normally hosts, runs in the library next to the client. The
# two talk through a pipe in memory in place of the socket, so there is no port and nothing leaves
# the process. rex_tracy_capture.h has the calls.

set(_tracy_ingame_dir ${CMAKE_CURRENT_LIST_DIR})
set(_capstone_dir "${REXGLUE_CAPSTONE_DIR}")
if (NOT EXISTS "${_capstone_dir}/arch/AArch64/AArch64Module.c")
  message(FATAL_ERROR "REXGLUE_TRACY_INGAME needs the source of Capstone 6 to show machine code. Set "
                      "REXGLUE_CAPSTONE_DIR to its folder. It is now '${_capstone_dir}'."
  )
endif ()

# Tracy with the overlay files and the patch, in the build folder. The submodule stays as it is.
set(_tracy_copy ${CMAKE_CURRENT_BINARY_DIR}/tracy-ingame)
set(_tracy_inputs
    ${_tracy_ingame_dir}/tracy.patch
    ${_tracy_ingame_dir}/overlay/public/common/TracySocket.hpp
    ${_tracy_ingame_dir}/overlay/public/common/TracySocket.cpp
    ${_tracy_ingame_dir}/overlay/public/client/TracySysTime.cpp
    ${TRACY_ROOT}/public/common/TracyVersion.hpp
    ${TRACY_ROOT}/public/client/TracyProfiler.cpp
    ${TRACY_ROOT}/public/client/TracySysTrace.cpp
    ${TRACY_ROOT}/server/TracyPopcnt.hpp
    ${TRACY_ROOT}/server/TracyWorker.cpp
)
set_property(
  DIRECTORY
  APPEND
  PROPERTY CMAKE_CONFIGURE_DEPENDS ${_tracy_inputs}
)
set(_tracy_stamp "")
foreach (_tracy_input IN LISTS _tracy_inputs)
  file(SHA256 ${_tracy_input} _tracy_hash)
  string(APPEND _tracy_stamp "${_tracy_hash}\n")
endforeach ()
set(_tracy_copied_stamp "")
if (EXISTS ${_tracy_copy}/stamp.txt)
  file(READ ${_tracy_copy}/stamp.txt _tracy_copied_stamp)
endif ()
if (NOT _tracy_stamp STREQUAL _tracy_copied_stamp)
  find_package(Git REQUIRED)
  file(REMOVE_RECURSE ${_tracy_copy})
  file(COPY ${TRACY_ROOT}/public ${TRACY_ROOT}/server DESTINATION ${_tracy_copy})
  # Inside a repository git apply skips the paths that are not below the current folder without an
  # error, so git must not find the repository around the build folder.
  cmake_path(GET _tracy_copy PARENT_PATH _tracy_ceiling)
  execute_process(
    COMMAND
      ${CMAKE_COMMAND} -E env --unset=GIT_DIR --unset=GIT_WORK_TREE
      GIT_CEILING_DIRECTORIES=${_tracy_ceiling} ${GIT_EXECUTABLE} apply --ignore-whitespace
      --whitespace=nowarn ${_tracy_ingame_dir}/tracy.patch
    WORKING_DIRECTORY ${_tracy_copy}
    RESULT_VARIABLE _tracy_result
    ERROR_VARIABLE _tracy_error
  )
  if (NOT _tracy_result EQUAL 0)
    message(FATAL_ERROR "tracy.patch does not fit this version of Tracy:\n${_tracy_error}")
  endif ()
  file(COPY ${_tracy_ingame_dir}/overlay/ DESTINATION ${_tracy_copy})
  file(WRITE ${_tracy_copy}/stamp.txt "${_tracy_stamp}")
endif ()
set(TRACY_ROOT ${_tracy_copy})
set(TRACY_PUBLIC_DIR ${TRACY_ROOT}/public)

# The Worker compresses with zstd and trains dictionaries, which zstd-compress leaves out.
set(_zstd_lib_dir ${CMAKE_CURRENT_SOURCE_DIR}/zstd/lib)
file(GLOB _tracy_zstd_sources ${_zstd_lib_dir}/common/*.c ${_zstd_lib_dir}/compress/*.c
     ${_zstd_lib_dir}/decompress/*.c ${_zstd_lib_dir}/dictBuilder/*.c
)
add_library(tracy-zstd STATIC ${_tracy_zstd_sources})
target_include_directories(tracy-zstd PUBLIC ${_zstd_lib_dir})
target_compile_definitions(
  tracy-zstd PRIVATE ZSTD_DISABLE_ASM ZSTD_LEGACY_SUPPORT=0 ZSTDLIB_VISIBILITY=
                     ZSTDERRORLIB_VISIBILITY= ZDICTLIB_VISIBILITY=
)
target_compile_options(tracy-zstd PRIVATE -w)

# Capstone with the options of Tracy's own build: x86 in Intel syntax and AArch64.
add_library(
  tracy-capstone STATIC
  ${_capstone_dir}/cs.c
  ${_capstone_dir}/Mapping.c
  ${_capstone_dir}/MCInst.c
  ${_capstone_dir}/MCInstrDesc.c
  ${_capstone_dir}/MCInstPrinter.c
  ${_capstone_dir}/MCRegisterInfo.c
  ${_capstone_dir}/SStream.c
  ${_capstone_dir}/utils.c
  ${_capstone_dir}/arch/X86/X86Disassembler.c
  ${_capstone_dir}/arch/X86/X86DisassemblerDecoder.c
  ${_capstone_dir}/arch/X86/X86IntelInstPrinter.c
  ${_capstone_dir}/arch/X86/X86InstPrinterCommon.c
  ${_capstone_dir}/arch/X86/X86Mapping.c
  ${_capstone_dir}/arch/X86/X86Module.c
  ${_capstone_dir}/arch/AArch64/AArch64BaseInfo.c
  ${_capstone_dir}/arch/AArch64/AArch64Disassembler.c
  ${_capstone_dir}/arch/AArch64/AArch64DisassemblerExtension.c
  ${_capstone_dir}/arch/AArch64/AArch64InstPrinter.c
  ${_capstone_dir}/arch/AArch64/AArch64Mapping.c
  ${_capstone_dir}/arch/AArch64/AArch64Module.c
)
target_include_directories(
  tracy-capstone
  PRIVATE ${_capstone_dir} ${_capstone_dir}/include
  PUBLIC ${_capstone_dir}/include/capstone
)
target_compile_definitions(
  tracy-capstone PRIVATE CAPSTONE_HAS_X86 CAPSTONE_HAS_AARCH64 CAPSTONE_X86_ATT_DISABLE
                         CAPSTONE_USE_SYS_DYN_MEM
)
target_compile_options(tracy-capstone PRIVATE -w)
set_target_properties(
  tracy-zstd tracy-capstone PROPERTIES POSITION_INDEPENDENT_CODE ON C_VISIBILITY_PRESET hidden
)

set(TRACY_INGAME_SOURCES
    ${TRACY_PUBLIC_DIR}/common/tracy_lz4hc.cpp
    ${TRACY_ROOT}/server/TracyMemory.cpp
    ${TRACY_ROOT}/server/TracyMmap.cpp
    ${TRACY_ROOT}/server/TracyPrint.cpp
    ${TRACY_ROOT}/server/TracySysUtil.cpp
    ${TRACY_ROOT}/server/TracyTaskDispatch.cpp
    ${TRACY_ROOT}/server/TracyTextureCompression.cpp
    ${TRACY_ROOT}/server/TracyThreadCompress.cpp
    ${TRACY_ROOT}/server/TracyWorker.cpp
    ${_tracy_ingame_dir}/rex_tracy_capture.cpp
    ${_tracy_ingame_dir}/rex_tracy_query.cpp
    ${_tracy_ingame_dir}/rex_tracy_stackframes.cpp
)
