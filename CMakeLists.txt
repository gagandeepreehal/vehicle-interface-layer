cmake_minimum_required(VERSION 3.20)
project(vehicle-interface-layer VERSION 0.1.0 LANGUAGES CXX)

include(CTest)
include(GNUInstallDirs)
option(VEHICLE_INTERFACE_WITH_ECAL "Build the eCAL 6.1 client and server" OFF)
option(VEHICLE_INTERFACE_WITH_PROTOBUF "Build the eCAL simulator with the shared protobuf schema" OFF)
if(VEHICLE_INTERFACE_WITH_PROTOBUF AND NOT VEHICLE_INTERFACE_WITH_ECAL)
    message(FATAL_ERROR "VEHICLE_INTERFACE_WITH_PROTOBUF requires VEHICLE_INTERFACE_WITH_ECAL")
endif()

find_package(nlohmann_json 3.11 CONFIG QUIET)
if(NOT nlohmann_json_FOUND)
    include(FetchContent)
    if(POLICY CMP0135)
        cmake_policy(SET CMP0135 NEW)
    endif()
    set(JSON_BuildTests OFF)
    set(JSON_Install OFF)
    FetchContent_Declare(nlohmann_json
        URL https://github.com/nlohmann/json/releases/download/v3.11.3/json.tar.xz
        URL_HASH SHA256=d6c65aca6b1ed68e7a182f4757257b107ae403032760ed6ef121c9d55e81757d)
    FetchContent_MakeAvailable(nlohmann_json)
endif()

add_library(vehicle_interface STATIC src/vehicleio.cpp src/vehicle_transport.cpp src/can.cpp)
target_compile_features(vehicle_interface PUBLIC cxx_std_17)
target_include_directories(vehicle_interface PUBLIC include)
target_link_libraries(vehicle_interface PRIVATE nlohmann_json::nlohmann_json)

add_executable(vehicle-interface src/main.cpp)
target_link_libraries(vehicle-interface PRIVATE vehicle_interface)

if(CMAKE_SYSTEM_NAME STREQUAL "Linux")
    target_sources(vehicle_interface PRIVATE src/socketcan.cpp)
endif()

if(VEHICLE_INTERFACE_WITH_ECAL OR (BUILD_TESTING AND CMAKE_SYSTEM_NAME STREQUAL "Linux"))
    find_package(Threads REQUIRED)
endif()

if(VEHICLE_INTERFACE_WITH_ECAL)
    find_package(eCAL 6.1...<6.2 CONFIG REQUIRED)
    target_sources(vehicle-interface PRIVATE src/ecal_transport.cpp)
    target_compile_definitions(vehicle-interface PRIVATE VEHICLE_INTERFACE_WITH_ECAL=1)
    target_link_libraries(vehicle-interface PRIVATE eCAL::core Threads::Threads)
endif()

if(VEHICLE_INTERFACE_WITH_PROTOBUF)
    find_package(Protobuf REQUIRED)
    add_library(vehicle_schemas STATIC
        schemas/Benchmarking.proto
        schemas/ControlData.proto
        schemas/ManualControlData.proto
        schemas/PixFeedbackData.proto)
    protobuf_generate(TARGET vehicle_schemas)
    target_include_directories(vehicle_schemas PUBLIC ${CMAKE_CURRENT_BINARY_DIR})
    target_link_libraries(vehicle_schemas PUBLIC protobuf::libprotobuf)
    target_compile_features(vehicle_schemas PUBLIC cxx_std_17)

    target_compile_definitions(vehicle-interface PRIVATE VEHICLE_INTERFACE_WITH_PROTOBUF=1)
    target_link_libraries(vehicle-interface PRIVATE vehicle_schemas eCAL::protobuf_core)
endif()

install(TARGETS vehicle_interface vehicle-interface
    RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR}
    ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR})
install(FILES include/vehicleio.hpp include/vehicle_transport.hpp
    DESTINATION ${CMAKE_INSTALL_INCLUDEDIR})
if(CMAKE_SYSTEM_NAME STREQUAL "Linux")
    install(FILES include/vehicle_socketcan.hpp DESTINATION ${CMAKE_INSTALL_INCLUDEDIR})
endif()

if(BUILD_TESTING)
    add_executable(vehicle_can_smoke tests/can_smoke.cpp)
    target_include_directories(vehicle_can_smoke PRIVATE src)
    target_link_libraries(vehicle_can_smoke PRIVATE vehicle_interface)
    if(CMAKE_SYSTEM_NAME STREQUAL "Linux")
        target_link_libraries(vehicle_can_smoke PRIVATE Threads::Threads)
    endif()
    add_test(NAME vehicle_can_codec COMMAND vehicle_can_smoke ${CMAKE_CURRENT_SOURCE_DIR}/examples)
    add_executable(vehicle_smoke tests/smoke.cpp)
    target_link_libraries(vehicle_smoke PRIVATE vehicle_interface)
    add_test(NAME vehicle_contract COMMAND vehicle_smoke)
    if(VEHICLE_INTERFACE_WITH_ECAL AND UNIX)
        add_test(NAME vehicle_ecal_json COMMAND sh ${CMAKE_CURRENT_SOURCE_DIR}/tests/ecal_smoke.sh
            $<TARGET_FILE:vehicle-interface> ${CMAKE_CURRENT_SOURCE_DIR}/examples)
        set_tests_properties(vehicle_ecal_json PROPERTIES TIMEOUT 15)
        if(VEHICLE_INTERFACE_WITH_PROTOBUF)
            add_executable(vehicle_protobuf_smoke tests/protobuf_smoke.cpp)
            target_link_libraries(vehicle_protobuf_smoke PRIVATE vehicle_schemas eCAL::protobuf_core Threads::Threads)
            add_test(NAME vehicle_ecal_protobuf COMMAND sh ${CMAKE_CURRENT_SOURCE_DIR}/tests/ecal_smoke.sh
                $<TARGET_FILE:vehicle-interface> ${CMAKE_CURRENT_SOURCE_DIR}/examples
                $<TARGET_FILE:vehicle_protobuf_smoke>)
            set_tests_properties(vehicle_ecal_protobuf PROPERTIES TIMEOUT 25)
        endif()
    endif()
    add_test(NAME vehicle_cli COMMAND ${CMAKE_COMMAND}
        -DCLI=$<TARGET_FILE:vehicle-interface> -P ${CMAKE_CURRENT_SOURCE_DIR}/tests/cli.cmake)
endif()
