# ProxQP is header-only. Use only the checksum-pinned release archive, avoiding
# the upstream build's unrelated unpinned documentation/Python submodules.
set(HARDPACT_PROXSUITE_ARCHIVE "${CMAKE_CURRENT_SOURCE_DIR}/build/hardpact-deps/proxsuite-v0.7.3.tar.gz" CACHE FILEPATH "Pinned ProxSuite archive")
# Fail configuration if the archive bytes differ, even when the filename/tag
# looks correct. Preparation downloads it; configuring never selects a new tag.
file(SHA256 "${HARDPACT_PROXSUITE_ARCHIVE}" prox_hash)
if(NOT prox_hash STREQUAL "e634babff534c8812c6dbc6b022b1d01f9a2a4a9a73cf87a6dc299a4de996904")
  message(FATAL_ERROR "ProxSuite archive mismatch; run scripts/prepare_hardpact.sh")
endif()
# Use a per-build extraction so separate toolchain/build directories do not
# mutate each other's dependency trees. Remove this vendor directory to force
# re-extraction if its contents have been edited after the initial hash check.
file(MAKE_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/hardpact-vendor")
if(NOT EXISTS "${CMAKE_CURRENT_BINARY_DIR}/hardpact-vendor/proxsuite-0.7.3/include/proxsuite/proxqp/dense/dense.hpp")
execute_process(COMMAND ${CMAKE_COMMAND} -E tar xzf "${HARDPACT_PROXSUITE_ARCHIVE}" WORKING_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/hardpact-vendor" RESULT_VARIABLE prox_extract_result)
if(NOT prox_extract_result EQUAL 0)
  message(FATAL_ERROR "Cannot extract pinned ProxSuite")
endif()
endif()
# Dense header-only use needs only the version configuration header; avoid the
# upstream Python/documentation build and its unrelated dependency downloads.
if(NOT EXISTS "${CMAKE_CURRENT_BINARY_DIR}/hardpact-vendor/proxsuite/config.hpp")
file(WRITE "${CMAKE_CURRENT_BINARY_DIR}/hardpact-vendor/proxsuite/config.hpp" "#pragma once\n#define PROXSUITE_VERSION \"0.7.3\"\n#define PROXSUITE_MAJOR_VERSION 0\n#define PROXSUITE_MINOR_VERSION 7\n#define PROXSUITE_PATCH_VERSION 3\n")
endif()
# Mechanics parity was established with this exact Pinocchio release. A version
# upgrade requires rechecking M, h, Jacobians and spatial acceleration conventions.
find_package(pinocchio 2.7.0 EXACT REQUIRED)
find_package(OpenSSL REQUIRED)
# Keep mechanics, QP assembly and ProxQP independent of LibTorch and DDS. This
# target uses Eigen double precision; float32 tensors remain in the next layer.
add_library(hardpact_core src/hardpact/settings.cpp src/hardpact/dynamics.cpp src/hardpact/assembly.cpp src/hardpact/solver.cpp)
target_include_directories(hardpact_core PUBLIC include PRIVATE "${CMAKE_CURRENT_BINARY_DIR}/hardpact-vendor" "${CMAKE_CURRENT_BINARY_DIR}/hardpact-vendor/proxsuite-0.7.3/include")
target_link_libraries(hardpact_core PUBLIC Eigen3::Eigen yaml-cpp pinocchio::pinocchio OpenSSL::Crypto)
enable_testing()
add_executable(hardpact_core_test tests/hardpact/core_test.cpp)
target_link_libraries(hardpact_core_test PRIVATE hardpact_core)
add_executable(hardpact_neural_test tests/hardpact/neural_test.cpp)
target_link_libraries(hardpact_neural_test PRIVATE hardpact_core ${TORCH_LIBRARIES})
set(HARDPACT_BUNDLE "${CMAKE_CURRENT_SOURCE_DIR}/models/nov29_14000_handoff")
add_test(NAME hardpact_core COMMAND hardpact_core_test "${HARDPACT_BUNDLE}")
# Retain strict neural fixture checks, including batch 8; the documented CPU
# decoder discrepancy is an actual failure, not an expected-pass exclusion.
add_test(NAME hardpact_neural COMMAND hardpact_neural_test "${HARDPACT_BUNDLE}")

# The controller adds the exported TorchScript methods. HARDPACT_ENABLED reaches
# HardwareBridge through go2_system, preserving the default PACT-only build.
add_library(hardpact_controller src/hardpact/controller.cpp)
target_link_libraries(hardpact_controller PUBLIC hardpact_core unitree_sdk2 ${TORCH_LIBRARIES})
target_link_libraries(go2_system hardpact_controller)
target_compile_definitions(go2_system PUBLIC HARDPACT_ENABLED=1)
add_executable(hardpact_loop_test tests/hardpact/loop_test.cpp)
target_link_libraries(hardpact_loop_test PRIVATE hardpact_controller)
add_test(NAME hardpact_loop COMMAND hardpact_loop_test "${CMAKE_CURRENT_SOURCE_DIR}/params/hardpact_config.yaml")
# Disable this optional harness on a hardware-only host without MuJoCo. It
# reuses the neighboring simulator's packet adapters with synchronous mock
# transport; no Python process or physical DDS channel participates in the test.
option(HARDPACT_MUJOCO_TEST "Build native headless simulation through mocked transport" ON)
if(HARDPACT_MUJOCO_TEST)
    find_package(mujoco REQUIRED)
    set(HARDPACT_SIM_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../hcr_unitree_mujoco" CACHE PATH "Simulator repository")
    add_executable(hardpact_mujoco_test tests/hardpact/mujoco_test.cpp)
    target_include_directories(hardpact_mujoco_test PRIVATE src "${HARDPACT_SIM_ROOT}/simulate/src")
    target_link_libraries(hardpact_mujoco_test PRIVATE go2_system mujoco::mujoco)
endif()
add_executable(hardpact_bridge_test tests/hardpact/bridge_test.cpp)
target_include_directories(hardpact_bridge_test PRIVATE src)
target_link_libraries(hardpact_bridge_test PRIVATE go2_system)
add_test(NAME hardpact_bridge COMMAND hardpact_bridge_test "${CMAKE_CURRENT_SOURCE_DIR}/params/hardpact_config.yaml")
add_executable(hardpact_thread_test tests/hardpact/thread_test.cpp)
target_include_directories(hardpact_thread_test PRIVATE src)
target_link_libraries(hardpact_thread_test PRIVATE go2_system)
add_test(NAME hardpact_thread COMMAND hardpact_thread_test "${CMAKE_CURRENT_SOURCE_DIR}/params/hardpact_config.yaml")

# The optional fine-tuned export uses the same controller. Register its fixture
# and bridge checks only after extraction; the original four tests stay intact.
set(HARDPACT_LIQUID_BUNDLE "${CMAKE_CURRENT_SOURCE_DIR}/models/liquid_finetuned_24000_handoff")
if(EXISTS "${HARDPACT_LIQUID_BUNDLE}/policy.pt")
    add_test(NAME hardpact_liquid_core COMMAND hardpact_core_test "${HARDPACT_LIQUID_BUNDLE}")
    add_test(NAME hardpact_liquid_neural COMMAND hardpact_neural_test "${HARDPACT_LIQUID_BUNDLE}" "${HARDPACT_BUNDLE}")
    add_test(NAME hardpact_liquid_loop COMMAND hardpact_loop_test "${CMAKE_CURRENT_SOURCE_DIR}/params/hardpact_liquid_config.yaml")
    add_test(NAME hardpact_liquid_bridge COMMAND hardpact_bridge_test "${CMAKE_CURRENT_SOURCE_DIR}/params/hardpact_liquid_config.yaml")
    add_test(NAME hardpact_liquid_thread COMMAND hardpact_thread_test "${CMAKE_CURRENT_SOURCE_DIR}/params/hardpact_liquid_config.yaml")
endif()

# RSS schema 20 retains the mechanics/QP contract but adds initial nominal
# torque to the physics decoder. Exercise the common tests with its own fixtures.
set(HARDPACT_RSS_BUNDLE "${CMAKE_CURRENT_SOURCE_DIR}/models/go2_rss_full_17500")
if(EXISTS "${HARDPACT_RSS_BUNDLE}/policy.pt")
    add_test(NAME hardpact_rss_core COMMAND hardpact_core_test "${HARDPACT_RSS_BUNDLE}")
    add_test(NAME hardpact_rss_neural COMMAND hardpact_neural_test "${HARDPACT_RSS_BUNDLE}" "${HARDPACT_BUNDLE}")
    add_test(NAME hardpact_rss_loop COMMAND hardpact_loop_test "${CMAKE_CURRENT_SOURCE_DIR}/params/hardpact_rss_config.yaml")
    add_test(NAME hardpact_rss_bridge COMMAND hardpact_bridge_test "${CMAKE_CURRENT_SOURCE_DIR}/params/hardpact_rss_config.yaml")
    add_test(NAME hardpact_rss_thread COMMAND hardpact_thread_test "${CMAKE_CURRENT_SOURCE_DIR}/params/hardpact_rss_config.yaml")
endif()
