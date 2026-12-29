/**
 * @file        cmake/tracy_absent.cpp
 * @brief       Lets a Windows library load without TracyClient.dll.
 *
 * @copyright   Copyright (c) 2026 Tom Clay <tomc@tctechstuff.com>
 *              All rights reserved.
 *
 * @license     BSD 3-Clause License
 *              See LICENSE file in the project root for full license text.
 */

// With REXGLUE_TRACY_OPTIONAL every library that calls Tracy delay-loads TracyClient.dll and holds
// this failure hook. When the file is not there, for example because an antivirus moved it to
// quarantine, each Tracy function becomes one that returns 0.
//
// 0 is a Tracy that is not started. Every zone, plot and lock call asks for that first. The return
// is safe for every signature on x64 and ARM64: the caller removes its own arguments, and each
// function that is called before that check returns a scalar or a small struct in a register.
//
// The hook is a variable of the delay-load helper, one in each library.

#if defined(_WIN32)

#include <windows.h>

#include <delayimp.h>

#include <cstdint>
#include <cstring>

namespace {

uintptr_t TracyAbsent() {
  return 0;
}

bool IsTracyClient(const char* dll) {
  return dll != nullptr && _strnicmp(dll, "TracyClient", 11) == 0;
}

/** Loads the file from the folder of this library, which the search of the program can leave out.
 */
HMODULE LoadBesideThisLibrary(const char* dll) {
  HMODULE library = nullptr;
  if (!GetModuleHandleExW(
          GET_MODULE_HANDLE_EX_FLAG_FROM_ADDRESS | GET_MODULE_HANDLE_EX_FLAG_UNCHANGED_REFCOUNT,
          reinterpret_cast<LPCWSTR>(&TracyAbsent), &library)) {
    return nullptr;
  }
  wchar_t path[MAX_PATH];
  const DWORD length = GetModuleFileNameW(library, path, MAX_PATH);
  if (length == 0 || length >= MAX_PATH) {
    return nullptr;
  }
  wchar_t* name = wcsrchr(path, L'\\');
  if (name == nullptr) {
    return nullptr;
  }
  ++name;
  const int space = static_cast<int>(MAX_PATH - (name - path));
  if (MultiByteToWideChar(CP_UTF8, 0, dll, -1, name, space) == 0) {
    return nullptr;
  }
  return LoadLibraryW(path);
}

FARPROC WINAPI TracyAbsentHook(unsigned notify, PDelayLoadInfo info) {
  if (info == nullptr || !IsTracyClient(info->szDll)) {
    return nullptr;
  }
  switch (notify) {
    case dliFailLoadLib: {
      HMODULE tracy = LoadBesideThisLibrary(info->szDll);
      // The module of the program has none of Tracy's names, so every lookup in it fails and comes
      // to the case below. Without a module the helper raises an exception.
      return reinterpret_cast<FARPROC>(tracy != nullptr ? tracy : GetModuleHandleW(nullptr));
    }
    case dliFailGetProc:
      return reinterpret_cast<FARPROC>(&TracyAbsent);
    default:
      return nullptr;
  }
}

}  // namespace

// The delayimp.h of the Windows SDK declares it const, the one of MinGW does not.
#if defined(_MSC_VER)
extern "C" const PfnDliHook __pfnDliFailureHook2 = TracyAbsentHook;
#else
extern "C" PfnDliHook __pfnDliFailureHook2 = TracyAbsentHook;
#endif

#endif  // defined(_WIN32)
