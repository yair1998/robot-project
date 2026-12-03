cmake_minimum_required(VERSION 3.16)

project(robot_agent)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(Protobuf REQUIRED)
find_package(gRPC CONFIG REQUIRED)
find_package(Threads REQUIRED)

set(PROTO_GENERATED_SOURCES
    generated/robot_channel.pb.cc
    generated/robot_channel.grpc.pb.cc
)

# Local perception, navigation and safety core. No gRPC or protobuf in here, so it is unit-testable on its own and
# ThreadSanitizer results on it are meaningful.
set(ROBOT_CORE_SOURCES
    src/core/command_mailbox.cpp
    src/core/control_core.cpp
    src/core/local_navigation.cpp
    src/core/local_perception.cpp
    src/core/local_safety.cpp
    src/core/motion_backend.cpp
    src/core/python_perception_adapter.cpp
    src/core/simulated_sensor_provider.cpp
)

add_library(robot_core STATIC ${ROBOT_CORE_SOURCES})
target_include_directories(robot_core PUBLIC src)
target_compile_options(robot_core PRIVATE -Wall -Wextra)
target_link_libraries(robot_core PUBLIC Threads::Threads)

add_executable(robot-agent
    src/main.cpp
    ${PROTO_GENERATED_SOURCES}
)

target_include_directories(robot-agent PRIVATE
    generated
)

target_link_libraries(robot-agent PRIVATE
    robot_core
    gRPC::grpc++
    protobuf::libprotobuf
)

add_executable(plumbing-tests
    tests/plumbing_test.cpp
    ${PROTO_GENERATED_SOURCES}
)

target_include_directories(plumbing-tests PRIVATE
    generated
)

target_link_libraries(plumbing-tests PRIVATE
    gRPC::grpc++
    protobuf::libprotobuf
)

# Deterministic tests of the core: no network, no sleeps, a ManualClock. Non-zero exit code on any failure.
add_executable(local-nav-tests tests/local_nav_test.cpp)
target_compile_options(local-nav-tests PRIVATE -Wall -Wextra)
target_link_libraries(local-nav-tests PRIVATE robot_core)

# ROBOT-frame golden trace (r01): today's behaviour of the Python adapter, LocalPerception and ControlCore for ROBOT-frame
# input, compared exactly at every gate. tests/data/robot_frame_golden.txt was generated once from the code before any
# BODY-frame work and is never regenerated or edited. Hermetic: no network, no sleeps, a ManualClock.
add_executable(robot-frame-golden-tests tests/robot_frame_golden_test.cpp)
target_compile_options(robot-frame-golden-tests PRIVATE -Wall -Wextra)
target_compile_definitions(robot-frame-golden-tests PRIVATE
    GOLDEN_FILE="${CMAKE_CURRENT_SOURCE_DIR}/tests/data/robot_frame_golden.txt")
target_link_libraries(robot-frame-golden-tests PRIVATE robot_core)

# BODY-frame perception (task M1): the pure placement math and uncertainty ledger, the robot-context plumbing, the adapter,
# the behaviour through ControlCore and the startup check. Hermetic: no network, no sleeps, a ManualClock. A binary of its own,
# so that local-nav-tests keeps a comparable check count.
add_executable(placement-tests tests/placement_test.cpp)
target_compile_options(placement-tests PRIVATE -Wall -Wextra)
target_compile_definitions(placement-tests PRIVATE
    VECTORS_FILE="${CMAKE_CURRENT_SOURCE_DIR}/tests/data/body_to_world_vectors.txt")
target_link_libraries(placement-tests PRIVATE robot_core)

# Hermetic wire-format tests of the generated message code: protobuf only - no gRPC channel, no server, no network.
# Non-zero exit code on any failure. The warning flags apply to the test source only, not to the generated code.
add_executable(wire-tests
    tests/wire_test.cpp
    generated/robot_channel.pb.cc
)
target_include_directories(wire-tests PRIVATE generated)
set_source_files_properties(tests/wire_test.cpp PROPERTIES COMPILE_OPTIONS "-Wall;-Wextra")
target_link_libraries(wire-tests PRIVATE protobuf::libprotobuf)

enable_testing()
add_test(NAME local_nav_tests COMMAND local-nav-tests)
add_test(NAME wire_tests COMMAND wire-tests)
add_test(NAME robot_frame_golden_tests COMMAND robot-frame-golden-tests)
add_test(NAME placement_tests COMMAND placement-tests)

# The same tests under ThreadSanitizer, with the core compiled in instrumented:  cmake -DROBOT_TSAN=ON ...
option(ROBOT_TSAN "Also build local-nav-tests-tsan (ThreadSanitizer)" OFF)
if(ROBOT_TSAN)
    add_executable(local-nav-tests-tsan tests/local_nav_test.cpp ${ROBOT_CORE_SOURCES})
    target_include_directories(local-nav-tests-tsan PRIVATE src)
    target_compile_options(local-nav-tests-tsan PRIVATE -fsanitize=thread -g -O1)
    target_link_options(local-nav-tests-tsan PRIVATE -fsanitize=thread)
    target_link_libraries(local-nav-tests-tsan PRIVATE Threads::Threads)
    add_test(NAME local_nav_tests_tsan COMMAND local-nav-tests-tsan)

    add_executable(placement-tests-tsan tests/placement_test.cpp ${ROBOT_CORE_SOURCES})
    target_include_directories(placement-tests-tsan PRIVATE src)
    target_compile_definitions(placement-tests-tsan PRIVATE
        VECTORS_FILE="${CMAKE_CURRENT_SOURCE_DIR}/tests/data/body_to_world_vectors.txt")
    target_compile_options(placement-tests-tsan PRIVATE -fsanitize=thread -g -O1)
    target_link_options(placement-tests-tsan PRIVATE -fsanitize=thread)
    target_link_libraries(placement-tests-tsan PRIVATE Threads::Threads)
    add_test(NAME placement_tests_tsan COMMAND placement-tests-tsan)
endif()
