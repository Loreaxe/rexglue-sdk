# PowerPC instruction decoder used by rexcodegen. Our own code, BSD 3-Clause (LICENSE here).
add_library(ppc_decoder STATIC ppc_decoder.cpp)
set_target_properties(ppc_decoder PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(ppc_decoder PUBLIC $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}>)
target_compile_features(ppc_decoder PUBLIC cxx_std_20)
