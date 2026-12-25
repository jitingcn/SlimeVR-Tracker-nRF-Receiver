#
# Copyright (c) 2018 Nordic Semiconductor
#
# SPDX-License-Identifier: LicenseRef-Nordic-5-Clause
#
cmake_minimum_required(VERSION 3.20.0)

# Configure build metadata from git (best-effort)
find_package(Git QUIET)

if(GIT_FOUND)
  execute_process(
    COMMAND ${GIT_EXECUTABLE} branch --show-current
    WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}
    OUTPUT_VARIABLE GIT_BRANCH
    OUTPUT_STRIP_TRAILING_WHITESPACE
    ERROR_QUIET
    )
  execute_process(
    COMMAND ${GIT_EXECUTABLE} config --get remote.origin.https.url
    WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}
    OUTPUT_VARIABLE GIT_REPO_URL
    OUTPUT_STRIP_TRAILING_WHITESPACE
    ERROR_QUIET
    )
  if("${GIT_REPO_URL}" STREQUAL "")
    execute_process(
      COMMAND ${GIT_EXECUTABLE} config --get remote.origin.url
      WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}
      OUTPUT_VARIABLE GIT_REPO_URL
      OUTPUT_STRIP_TRAILING_WHITESPACE
      ERROR_QUIET
      )
  endif()
endif()

if("${GIT_BRANCH}" STREQUAL "")
  set(GIT_BRANCH unknown)
  message(WARNING "Unknown Git Branch")
endif()
# Normalize GitHub SSH URLs to HTTPS for display in firmware info
if(GIT_REPO_URL MATCHES "^git@github\\.com:(.+)$")
  set(GIT_REPO_URL "https://github.com/${CMAKE_MATCH_1}")
elseif(GIT_REPO_URL MATCHES "^ssh://git@github\\.com/(.+)$")
  set(GIT_REPO_URL "https://github.com/${CMAKE_MATCH_1}")
endif()
string(REGEX REPLACE "\\.git$" "" GIT_REPO_URL "${GIT_REPO_URL}")

if("${GIT_REPO_URL}" STREQUAL "")
  set(GIT_REPO_URL unknown)
  message(WARNING "Unknown Git Repo URL")
endif()
# Pass metadata to C compilation units
add_compile_definitions(
  FW_GIT_BRANCH="${GIT_BRANCH}"
  FW_GIT_REPO_URL="${GIT_REPO_URL}"
)

set(SLIMEVR_RECEIVER_HID_OVERLAY ${CMAKE_CURRENT_SOURCE_DIR}/boards/receiver_hid.overlay)
set(SLIMEVR_RECEIVER_ENTROPY_OVERLAY ${CMAKE_CURRENT_SOURCE_DIR}/boards/receiver_entropy.overlay)

if(DEFINED EXTRA_DTC_OVERLAY_FILE)
  set(EXTRA_DTC_OVERLAY_FILE ${SLIMEVR_RECEIVER_HID_OVERLAY} ${EXTRA_DTC_OVERLAY_FILE} ${SLIMEVR_RECEIVER_ENTROPY_OVERLAY})
else()
  set(EXTRA_DTC_OVERLAY_FILE ${SLIMEVR_RECEIVER_HID_OVERLAY} ${SLIMEVR_RECEIVER_ENTROPY_OVERLAY})
endif()

find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(NONE)

file(GLOB_RECURSE app_sources CONFIGURE_DEPENDS src/*.c)
if(NOT CONFIG_RELAY)
  list(FILTER app_sources EXCLUDE REGEX ".*/connection/relay_coord\\.c$")
endif()
if(NOT CONFIG_RECEIVER_HID_CONSOLE)
  list(FILTER app_sources EXCLUDE REGEX ".*/hid_console\\.c$")
endif()
# Data collection: choose HID or CDC implementation, or exclude both
if(CONFIG_DATA_COLLECT)
  if(CONFIG_DATA_COLLECT_HID)
    # HID mode: exclude CDC implementation
    list(FILTER app_sources EXCLUDE REGEX ".*data_collect\\.c$")
  else()
    # CDC mode: exclude HID implementation
    list(FILTER app_sources EXCLUDE REGEX ".*data_collect_hid\\.c$")
  endif()
else()
  # No data collection: exclude both
  list(FILTER app_sources EXCLUDE REGEX ".*data_collect.*\\.c$")
endif()
if(CONFIG_RECEIVER_OTA_RAM_ENGINE)
  # Build the RAM-copied OTA engine blob without LTO, jump tables, or
  # implicit libc pattern replacements so every instruction and literal
  # stays self-contained inside .ota_ram_engine.
  set_source_files_properties(src/receiver_ota_ram.c PROPERTIES
    COMPILE_OPTIONS "-fno-lto;-Os;-fno-jump-tables;$<$<C_COMPILER_ID:GNU>:-fno-tree-loop-distribute-patterns>;-fno-builtin"
  )
  zephyr_linker_sources(ROM_SECTIONS src/ota_ram_engine.ld)
else()
  list(FILTER app_sources EXCLUDE REGEX ".*receiver_ota_ram\\.c$")
endif()
if(CONFIG_RECEIVER_OTA_RAM_ENGINE OR CONFIG_BOOTLOADER_MCUBOOT)
  list(FILTER app_sources EXCLUDE REGEX ".*receiver_ota_copy\\.c$")
else()
  set_source_files_properties(src/receiver_ota_copy.c PROPERTIES
    COMPILE_OPTIONS "-fno-lto;-Os;-fno-jump-tables;$<$<C_COMPILER_ID:GNU>:-fno-tree-loop-distribute-patterns>;-fno-builtin;-fno-stack-protector"
  )
endif()
set_source_files_properties(src/receiver_ota_bl.c PROPERTIES
  COMPILE_OPTIONS "-fno-lto;-Os;-fno-jump-tables;$<$<C_COMPILER_ID:GNU>:-fno-tree-loop-distribute-patterns>;-fno-builtin;-fno-stack-protector"
)
# NORDIC SDK APP START
target_sources(app PRIVATE ${app_sources})
# NORDIC SDK APP END

# One UTC stamp for the app sources and generated configuration; a no-op build keeps it.
file(GLOB_RECURSE fw_headers CONFIGURE_DEPENDS src/*.h src/*.inc)
set(fw_stamp "${CMAKE_CURRENT_BINARY_DIR}/fw_build_stamp.h")
set(stamp_script "${CMAKE_CURRENT_SOURCE_DIR}/cmake/write_build_stamp.cmake")
set(stamp_inputs "${CMAKE_CURRENT_BINARY_DIR}/fw_build_inputs")
file(GENERATE OUTPUT "${stamp_inputs}" CONTENT "${app_sources}\n${fw_headers}\n")
add_custom_command(
  OUTPUT "${fw_stamp}"
  COMMAND ${CMAKE_COMMAND} "-DOUTPUT=${fw_stamp}" -P "${stamp_script}"
  DEPENDS ${app_sources} ${fw_headers} "${stamp_inputs}" "${stamp_script}" "${CMAKE_CURRENT_LIST_FILE}"
    "${AUTOCONF_H}" "${DEVICETREE_GENERATED_H}"
    "${ZEPHYR_BINARY_DIR}/include/generated/zephyr/app_version.h"
  VERBATIM
)
target_sources(app PRIVATE "${fw_stamp}")
target_include_directories(app PRIVATE src "${CMAKE_CURRENT_BINARY_DIR}")
