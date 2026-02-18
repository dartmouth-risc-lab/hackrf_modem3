cmake_minimum_required(VERSION 3.16)
project(hackrf_modem3 CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(PkgConfig REQUIRED)
pkg_check_modules(HACKRF REQUIRED libhackrf)

include_directories(
  ${HACKRF_INCLUDE_DIRS}
  ${CMAKE_CURRENT_SOURCE_DIR}
)
# ---- liquid-dsp (Homebrew, Apple Silicon) ----
set(LIQUID_ROOT "/opt/homebrew/opt/liquid-dsp")
set(LIQUID_INCLUDE_DIR "${LIQUID_ROOT}/include")
set(LIQUID_LIBRARY "${LIQUID_ROOT}/lib/libliquid.dylib")


link_directories(${HACKRF_LIBRARY_DIRS})
add_definitions(${HACKRF_CFLAGS_OTHER})

add_executable(tx_test
  src/tx_test.cc
  modem/packetizer.cc
  modem/modulator.cc
)

target_link_libraries(tx_test
  ${HACKRF_LIBRARIES}
  pthread
  m
)

add_executable(rx_view
  src/rx_view.cc
  modem/packetizer.cc
  modem/costas_loop.cc
  modem/mueller_muller.cc
)

target_link_libraries(rx_view
  ${HACKRF_LIBRARIES}
  pthread
  m
  ${LIQUID_LIBRARY}
)

target_include_directories(rx_view PRIVATE ${LIQUID_INCLUDE_DIR})

add_executable(rx_peak
  src/rx_peak.cc
  modem/costas_loop.cc
  modem/mueller_muller.cc
)

target_link_libraries(rx_peak
  ${HACKRF_LIBRARIES}
  pthread
  m
  ${LIQUID_LIBRARY}
)

target_include_directories(rx_peak PRIVATE ${LIQUID_INCLUDE_DIR})

add_executable(tx_robust
  src/tx_robust.cc
  modem/modulator.cc
)

target_link_libraries(tx_robust
  ${HACKRF_LIBRARIES}
  pthread
  m
)

add_executable(rx_robust
  src/rx_robust.cc
  modem/costas_loop.cc
  modem/mueller_muller.cc
)

target_link_libraries(rx_robust
  ${HACKRF_LIBRARIES}
  pthread
  m
  ${LIQUID_LIBRARY}
)

target_include_directories(rx_robust PRIVATE ${LIQUID_INCLUDE_DIR})
