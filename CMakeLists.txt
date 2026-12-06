# CMake build for dump1090 with ASTERIX output (Cat 021/023/247) and an
# optional HackRF One / PortaPack input.
#
#   cmake -B build && cmake --build build
#
# Options (pass with -D<OPTION>=ON/OFF on the cmake command line):
#
#   NOHW      OFF   Build without the RTL-SDR input (no librtlsdr at all;
#                   --net-only / --ifile / the ASTERIX output and the
#                   HackRF input still work).  When OFF, librtlsdr is
#                   searched with pkg-config; if it is not found the
#                   build falls back to this mode automatically.
#   NOHACKRF  OFF   Do not build the HackRF One / PortaPack input.  When
#                   OFF, libhackrf is searched with pkg-config and the
#                   input is added automatically when the development
#                   files are found.
#
# Targets:
#   dump1090       the decoder utility
#   dump1090_core  static library of the decoder core -> libdump1090.a
#                  (for embedding, e.g. through src/cpp/)
#   dump1090pp     C++ wrapper demo program (see src/cpp/)
#   s8tou8         signed -> unsigned 8-bit I/Q converter (plain)
#   iq_shift       the same plus offset tuning: removes the HackRF DC
#                  offset spike and undoes the LO offset, for pipelines
#                  like: hackrf_transfer ... | ./iq_shift | ./dump1090
#                  --ifile -
#
# Tests (end-to-end, no receiver hardware needed):
#   ctest --test-dir build
#
# Copyright (C) 2012 by Salvatore Sanfilippo <antirez@gmail.com>
# BSD licensed, see the LICENSE file.

cmake_minimum_required(VERSION 3.10)

project(dump1090 LANGUAGES C CXX)

if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE RelWithDebInfo
        CACHE STRING "Build type (RelWithDebInfo, Release, Debug, ...)" FORCE)
endif()

# ---- Receiver input configuration ------------------------------------------

option(NOHW     "Build without the RTL-SDR input (no librtlsdr)" OFF)
option(NOHACKRF "Build without the HackRF One / PortaPack input (no libhackrf)" OFF)
option(WITH_TESTS "Register the end-to-end tests with CTest" ON)

find_package(PkgConfig QUIET)

set(DUMP1090_WITH_RTLSDR OFF)
if(NOT NOHW)
    if(PKG_CONFIG_FOUND)
        pkg_check_modules(RTLSDR QUIET IMPORTED_TARGET librtlsdr)
    endif()
    if(RTLSDR_FOUND)
        set(DUMP1090_WITH_RTLSDR ON)
        message(STATUS "RTL-SDR input  : enabled (librtlsdr found)")
    else()
        message(STATUS "RTL-SDR input  : NOT available (librtlsdr not found;"
                       " the build works with --net-only and --ifile;"
                       " pass -DNOHW=ON to make this explicit)")
    endif()
else()
    message(STATUS "RTL-SDR input  : disabled (NOHW)")
endif()

set(DUMP1090_WITH_HACKRF OFF)
if(NOT NOHACKRF)
    if(PKG_CONFIG_FOUND)
        pkg_check_modules(HACKRF QUIET IMPORTED_TARGET libhackrf)
    endif()
    if(HACKRF_FOUND)
        set(DUMP1090_WITH_HACKRF ON)
        message(STATUS "HackRF input  : enabled (libhackrf found)")
    else()
        message(STATUS "HackRF input  : not found (libhackrf development"
                       " files absent); -DHAVE_HACKRF is not defined")
    endif()
else()
    message(STATUS "HackRF input  : disabled (NOHACKRF)")
endif()

# ---- Common compile settings -----------------------------------------------

add_compile_options(-Wall -W)

find_package(Threads REQUIRED)

set(DUMP1090_CORE_SOURCES
    src/dump1090.c
    src/anet.c
    src/asterix.c
    src/hackrf_rx.c)

# ---- Decoder core: libdump1090.a -------------------------------------------

add_library(dump1090_core STATIC ${DUMP1090_CORE_SOURCES})
set_target_properties(dump1090_core PROPERTIES
    OUTPUT_NAME dump1090
    POSITION_INDEPENDENT_CODE ON)
target_include_directories(dump1090_core PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/src>)
target_link_libraries(dump1090_core PUBLIC Threads::Threads)
target_link_libraries(dump1090_core INTERFACE m)

if(DUMP1090_WITH_RTLSDR)
    target_link_libraries(dump1090_core PUBLIC PkgConfig::RTLSDR)
else()
    target_compile_definitions(dump1090_core PUBLIC $<BUILD_INTERFACE:NO_RTLSDR>)
endif()

if(DUMP1090_WITH_HACKRF)
    target_compile_definitions(dump1090_core PUBLIC $<BUILD_INTERFACE:HAVE_HACKRF>)
    target_link_libraries(dump1090_core PUBLIC PkgConfig::HACKRF)
endif()

# ---- The dump1090 utility ---------------------------------------------------

add_executable(dump1090 src/dump1090_main.c)
target_link_libraries(dump1090 PRIVATE dump1090_core)

# ---- C++ wrapper demo --------------------------------------------------------

add_executable(dump1090pp
    src/cpp/dump1090pp.cpp
    src/cpp/dump1090pp_example.cpp)
target_link_libraries(dump1090pp PRIVATE dump1090_core)
set_target_properties(dump1090pp PROPERTIES
    CXX_STANDARD 11
    CXX_STANDARD_REQUIRED ON
    CXX_EXTENSIONS OFF)

# ---- I/Q converter tools ----------------------------------------------------

add_executable(s8tou8 src/tools/s8tou8.c)

add_executable(iq_shift src/tools/iq_shift.c)
target_include_directories(iq_shift PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/src)
target_link_libraries(iq_shift PRIVATE m)

# ---- End-to-end tests (no receiver hardware needed) --------------------------

if(WITH_TESTS)
    enable_testing()
    find_package(Python3 QUIET COMPONENTS Interpreter)
    if(Python3_FOUND)
        add_test(NAME asterix_e2e
            COMMAND ${Python3_EXECUTABLE}
                    ${CMAKE_CURRENT_SOURCE_DIR}/src/tools/asterix_test.py)
        add_test(NAME adsb_iq
            COMMAND ${Python3_EXECUTABLE}
                    ${CMAKE_CURRENT_SOURCE_DIR}/src/tools/adsb_iq_test.py)
        # The tests look for the binaries in the working directory
        # (the build tree), see find_binary() in the scripts.
        set_tests_properties(asterix_e2e adsb_iq PROPERTIES
            WORKING_DIRECTORY ${CMAKE_BINARY_DIR})
        set_tests_properties(adsb_iq PROPERTIES DEPENDS asterix_e2e)
    else()
        message(STATUS "Python3 not found: CTest end-to-end tests disabled")
    endif()
endif()

# ---- Installation ------------------------------------------------------------

include(GNUInstallDirs)

install(TARGETS dump1090 dump1090pp s8tou8 iq_shift dump1090_core
    RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR}
    LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
    ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR})
install(FILES
    src/dump1090.h
    src/anet.h
    src/asterix.h
    src/hackrf_rx.h
    src/iq_dsp.h
    src/cpp/dump1090pp.hpp
    DESTINATION ${CMAKE_INSTALL_INCLUDEDIR}/dump1090)
install(FILES gmap.html
    DESTINATION ${CMAKE_INSTALL_DATADIR}/dump1090)

# ---- Configuration summary ---------------------------------------------------

message(STATUS "")
message(STATUS "dump1090 configuration summary")
message(STATUS "  build type     : ${CMAKE_BUILD_TYPE}")
message(STATUS "  RTL-SDR input  : ${DUMP1090_WITH_RTLSDR}")
message(STATUS "  HackRF input   : ${DUMP1090_WITH_HACKRF}")
if(WITH_TESTS)
    message(STATUS "  CTest tests    : on")
else()
    message(STATUS "  CTest tests    : off")
endif()
message(STATUS "")
