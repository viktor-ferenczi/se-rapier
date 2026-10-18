cmake_minimum_required(VERSION 3.16)
project(abi_bench CXX)
set(CMAKE_CXX_STANDARD 17)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
# HAVOK_LIB: a libHavok.so to link against. Either linux-native-wrappers' build (the real
# Havok through the PE loader) or havok-shim's; at run time LD_LIBRARY_PATH picks which.
set(HAVOK_LIB "" CACHE FILEPATH "libHavok.so to link against")
add_executable(abi_bench abi_bench.cpp)
target_link_libraries(abi_bench PRIVATE ${HAVOK_LIB} pthread)
get_filename_component(HAVOK_DIR ${HAVOK_LIB} DIRECTORY)
set_target_properties(abi_bench PROPERTIES BUILD_RPATH ${HAVOK_DIR})
