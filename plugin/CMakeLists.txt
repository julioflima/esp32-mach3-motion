cmake_minimum_required(VERSION 3.16)
project(Esp32Motion CXX)

# Mach3 headers (MachIncludes). The workflow downloads them from the step2mach project.
set(MACH_INCLUDES "${CMAKE_CURRENT_SOURCE_DIR}/sdk/MachIncludes" CACHE PATH "MachIncludes folder")

add_library(Esp32Motion SHARED Esp32Motion.cpp SerialLink.cpp)
target_include_directories(Esp32Motion PRIVATE ${MACH_INCLUDES} ${CMAKE_CURRENT_SOURCE_DIR}/../common)
target_compile_definitions(Esp32Motion PRIVATE _CRT_SECURE_NO_WARNINGS _MBCS)
target_link_libraries(Esp32Motion PRIVATE shell32 user32 advapi32 winmm ws2_32 iphlpapi)
# Static runtime: the DLL does not need the Visual C++ Redistributable on the Mach3 PC
set_property(TARGET Esp32Motion PROPERTY MSVC_RUNTIME_LIBRARY "MultiThreaded")
target_compile_options(Esp32Motion PRIVATE /W3 /Zp8)
