cmake_minimum_required(VERSION 3.16 FATAL_ERROR)

# Machine-specific dependency roots. Supply these with -D on each machine.
set(PACT_CUDA_ROOT "" CACHE PATH "CUDA toolkit root (for example /usr/local/cuda)")
set(PACT_TORCH_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../libtorch" CACHE PATH "LibTorch installation root")
set(PACT_UNITREE_SDK2_ROOT "/opt/unitree_robotics" CACHE PATH "unitree_sdk2 installation prefix")

if(PACT_CUDA_ROOT)
    set(CUDA_TOOLKIT_ROOT_DIR "${PACT_CUDA_ROOT}" CACHE PATH "" FORCE)
    set(CUDAToolkit_ROOT "${PACT_CUDA_ROOT}" CACHE PATH "" FORCE)
    set(CMAKE_CUDA_COMPILER "${PACT_CUDA_ROOT}/bin/nvcc" CACHE FILEPATH "" FORCE)
endif()

project(go2_deploy LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

list(PREPEND CMAKE_PREFIX_PATH
    "${PACT_UNITREE_SDK2_ROOT}"
    "${PACT_TORCH_ROOT}")

set(Torch_DIR "${PACT_TORCH_ROOT}/share/cmake/Torch" CACHE PATH "Directory containing TorchConfig.cmake")

find_package(unitree_sdk2 REQUIRED)
find_package(Torch REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(Eigen3 REQUIRED)

message(STATUS "Target processor: ${CMAKE_SYSTEM_PROCESSOR}")
message(STATUS "CUDA root: ${PACT_CUDA_ROOT}")
message(STATUS "Torch root: ${PACT_TORCH_ROOT}")
message(STATUS "unitree_sdk2 root: ${PACT_UNITREE_SDK2_ROOT}")

add_library(go2_system
    src/HardwareBridge.cpp)

target_include_directories(go2_system PUBLIC
    include
    ${TORCH_INCLUDE_DIRS})

target_link_libraries(go2_system
    unitree_sdk2
    yaml-cpp
    Eigen3::Eigen
    ${TORCH_LIBRARIES})

add_executable(go2_deploy
    src/main.cpp)

target_compile_definitions(go2_deploy PRIVATE GO2_SOURCE_ROOT="${CMAKE_CURRENT_SOURCE_DIR}")

target_link_libraries(go2_deploy
    go2_system
)

# Generate a project-local launcher that selects the CycloneDDS libraries from
# the same unitree_sdk2 installation used at configure time. This avoids ROS
# environments overriding them through LD_LIBRARY_PATH.
configure_file(
    scripts/run_go2_deploy.sh.in
    "${CMAKE_CURRENT_BINARY_DIR}/run_go2_deploy.sh"
    @ONLY)

# Read-only DDS diagnostic: subscribes to rt/lowstate and never publishes commands.
add_executable(dds_connectivity_test
    tools/dds_connectivity_test.cpp)

target_link_libraries(dds_connectivity_test
    unitree_sdk2)


# JETSON ORIN HANDOFF -- comments only; implement on the robot after inspection.
# PACT_TARGET_ARCH below is a PROPOSED option, not an implemented build flag.
# The current workstation build and runtime/controller behavior stay unchanged.
#
# 1. Inspect the robot before choosing dependencies:
#      uname -m
#      cat /etc/nv_tegra_release
#      dpkg-query -W nvidia-jetpack
#    The metapackage may be absent; inspect installed L4T/CUDA packages as well.
#    Locate TorchConfig.cmake and inspect libtorch.so/libddsc.so with `file`.
#    Do not assume the old Python 3.8 path or copy workstation binaries/build/.
#    JetPack version and the robot's existing Torch installation are not yet
#    known. NVIDIA's compatibility matrix is the source for CUDA-enabled Torch:
#    https://docs.nvidia.com/deeplearning/frameworks/install-pytorch-jetson-platform-release-notes/pytorch-jetson-rel.html
#
# 2. Add a cache STRING PACT_TARGET_ARCH with choices x86 and jetson. Detect a
#    sensible default from CMAKE_SYSTEM_PROCESSOR after project(), and reject
#    unsupported values. x86 means x86_64, jetson means aarch64 Orin. Verify the
#    compiler's actual target too (e.g. compile checks for __x86_64__/__aarch64__)
#    so selecting jetson on an x86 compiler cannot silently build an x86 binary.
#    This is a NATIVE build selector, not a cross-compilation toolchain. Keep
#    build/hardpact and build/hardpact-jetson separate; never reuse their caches.
#    Put this selection before dependency discovery so defaults can depend on it.
#
# 3. Default single-config builds to Release only when the user did not specify
#    a build type. Current workstation targets use -O3 -DNDEBUG. Preserve finite
#    checks/numerics: do not add -Ofast or -ffast-math. Never pass x86 AVX/SSE flags
#    to ARM. Any optional Orin CPU tuning must be compiler-tested on that machine;
#    architecture selection itself need not introduce extra instruction tuning.
#    Preserve DACT and HARDPACT=OFF builds; no runtime architecture branches.
#
# 4. Keep PACT_TORCH_ROOT, PACT_UNITREE_SDK2_ROOT and PACT_CUDA_ROOT configurable.
#    For Jetson, require an explicit valid ARM Torch root instead of silently
#    taking ../libtorch (which is x86 on this workstation). CUDA is needed at
#    configure/link time only if the selected Torch package requires it. HardPACT
#    currently runs CPU inference; a Jetson build must not silently move it to
#    CUDA, change precision, neural methods, solver settings or control timing.
#    Unitree SDK2 and its CycloneDDS libraries must be installed for aarch64.
#    Retain the generated launcher selecting that same SDK's DDS libraries.
#
# 5. Verify C++ ABI compatibility across Torch, SDK2, yaml-cpp and Pinocchio.
#    Honor TORCH_CXX_FLAGS consistently across interacting targets (including
#    hardpact_core); changing only the controller's _GLIBCXX_USE_CXX11_ABI can
#    create an ABI split at std::string boundaries. Prefer a configure-time
#    compile/link probe using real Torch/yaml/SDK string APIs; never RUN a probe
#    that initializes DDS. Confirm Pinocchio linkage in the full build. Reject
#    incompatible prebuilt libraries with an actionable message instead of
#    suppressing link errors. Inspect cached Torch_DIR/unitree_sdk2_DIR when
#    changing roots; use a fresh build directory to avoid stale package choices.
#
# 6. In cmake/hardpact.cmake, default HARDPACT_MUJOCO_TEST to OFF for jetson and
#    ON for x86, preserving explicit user overrides. Hardware compilation must
#    not require MuJoCo or the neighboring simulator repository. Keep the native
#    core/neural/loop/bridge/thread tests available for robot-local dry runs.
#    Keep Pinocchio EXACT 2.7.0 and checksum-pinned ProxSuite 0.7.3; install/build
#    ARM dependencies rather than relaxing their pins to make discovery pass.
#    Eigen 3.4.0 and LibTorch 2.8.0 were validated on x86. A different robot Torch
#    version needs export/API/fixture validation; JetPack compatibility alone
#    does not establish checkpoint parity. No Python enters the runtime loop.
#
# 7. Model directories and dependency archives are ignored by Git. Copy the
#    original ZIPs and run scripts/prepare_hardpact.sh separately for each of
#    nov29_14000_handoff.zip and liquid_finetuned_24000_handoff.zip. This verifies
#    their checksums, extracts the models and prepares the pinned ProxSuite tar.
#    Do not edit the bundle or replace it with newer training defaults.
#
# Existing-options example for NATIVE compilation on the robot (replace paths;
# append -DPACT_TARGET_ARCH=jetson only AFTER implementing the proposed option):
# cmake -S . -B build/hardpact-jetson \
#   -DHARDPACT=ON -DHARDPACT_MUJOCO_TEST=OFF -DCMAKE_BUILD_TYPE=Release \
#   -DPACT_TORCH_ROOT=/path/to/aarch64/torch \
#   -DPACT_UNITREE_SDK2_ROOT=/opt/unitree_robotics \
#   -DCMAKE_PREFIX_PATH=/path/to/aarch64/pinocchio-prefix
# Add -DPACT_CUDA_ROOT=/usr/local/cuda if required by the chosen Torch package.
# cmake --build build/hardpact-jetson -j2
# ctest --test-dir build/hardpact-jetson --output-on-failure
# ./build/hardpact-jetson/run_go2_deploy.sh \
#   --config params/hardpact_liquid_config.yaml --dry-run 200
#
# These dry-run/tests use mocked transport, not physical actuation. Report all
# fixture failures rather than weakening tolerances (see docs/VALIDATION.rst
# for the existing neural CPU discrepancy). Measure latency on the real Orin;
# x86 timing is not a Jetson guarantee. Do not change the YAML's 10/50/100 ms
# deadline/command/sensor limits as a side effect of selecting an architecture.
# Live transport remains a separate runtime choice via the positional network
# interface argument; merely compiling for Jetson must not select hardware DDS.

# Opt in without adding Pinocchio/ProxQP requirements to existing PACT builds.
# All HardPACT-specific targets and fixtures are contained in this include.
option(HARDPACT "Build pinned full-substep HardPACT controller" OFF)
if(HARDPACT)
    include(cmake/hardpact.cmake)
endif()
