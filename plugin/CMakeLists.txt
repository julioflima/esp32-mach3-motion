cmake_minimum_required(VERSION 3.16)
project(Esp32Motion CXX)

# Headers do Mach3 (MachIncludes). O workflow baixa do projeto step2mach.
set(MACH_INCLUDES "${CMAKE_CURRENT_SOURCE_DIR}/sdk/MachIncludes" CACHE PATH "Pasta MachIncludes")

add_library(Esp32Motion SHARED Esp32Motion.cpp SerialLink.cpp)
target_include_directories(Esp32Motion PRIVATE ${MACH_INCLUDES} ${CMAKE_CURRENT_SOURCE_DIR}/../common)
target_compile_definitions(Esp32Motion PRIVATE _CRT_SECURE_NO_WARNINGS _MBCS)
target_link_libraries(Esp32Motion PRIVATE shell32 user32 advapi32)
# Runtime estático: a DLL não depende do Visual C++ Redistributable no PC do Mach3
set_property(TARGET Esp32Motion PROPERTY MSVC_RUNTIME_LIBRARY "MultiThreaded")
# /utf-8: fonte e strings em UTF-8 (os textos são convertidos para ANSI/Unicode na hora de mostrar)
target_compile_options(Esp32Motion PRIVATE /W3 /Zp8 /utf-8)
