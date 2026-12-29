cmake_minimum_required(VERSION 3.15)
project(apriltag_openvr_driver LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if (MSVC)
    set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} /W4 /WX /EHsc /DWIN32_LEAN_AND_MEAN")
    set(CMAKE_CXX_FLAGS_RELEASE "/O2 /Ob2 /DNDEBUG")
endif()

set(OPENVR_INCLUDE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../third_party/openvr/headers")

add_library(driver_openvr SHARED
    driver_main.cpp
)

target_include_directories(driver_openvr PRIVATE
    ${OPENVR_INCLUDE_DIR}
)

target_compile_definitions(driver_openvr PRIVATE
    OPENVR_DRIVER
)

if (MSVC)
    target_link_libraries(driver_openvr PRIVATE
        ws2_32.lib
    )
endif()

set_target_properties(driver_openvr PROPERTIES
    OUTPUT_NAME "driver_openvr"
    PREFIX ""
    SUFFIX ".dll"
    LIBRARY_OUTPUT_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}/bin/win64"
    RUNTIME_OUTPUT_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}/bin/win64"
    VS_DEBUGGER_WORKING_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}"
)