cmake_minimum_required(VERSION 3.22)

# Must be set before project(): arm64 Macs start at macOS 11.
set(CMAKE_OSX_DEPLOYMENT_TARGET "11.0" CACHE STRING "Minimum macOS version")

# Windows: link the C++ runtime statically, so that nobody has to install a redistributable.
set(CMAKE_MSVC_RUNTIME_LIBRARY "MultiThreaded$<$<CONFIG:Debug>:Debug>")

project(Ejder VERSION 1.0.1 LANGUAGES C CXX)

if(MSVC AND NOT CMAKE_CXX_COMPILER_ID MATCHES "Clang")
    message(FATAL_ERROR "Ejder uses Clang / GCC language extensions. On Windows, configure with clang-cl (see README).")
endif()

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
    set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

option(EJDER_BUILD_PLUGIN "Build the JUCE plugin targets (VST3 / AU / Standalone) and the JUCE-based tools" ON)
option(EJDER_BUILD_TESTS  "Build the core unit tests (no JUCE needed)" ON)
option(EJDER_COPY_AFTER_BUILD "Copy the built plugins into ~/Library/Audio/Plug-Ins after every build" OFF)
option(EJDER_STUB_ENGINE "Link the pass-through stub engine (core/stub) instead of core/src/engine" OFF)
if(APPLE)
    set(ejder_portable_default OFF)
else()
    set(ejder_portable_default ON)
endif()
option(EJDER_PORTABLE_MATH "Use core/portable instead of Apple's Accelerate framework (always on outside macOS)" ${ejder_portable_default})
set(EJDER_CORE_MODULES "" CACHE STRING
    "Semicolon-separated list of core modules (sub-folders of core/src) to build. Empty = all of them, 'none' = only the shared basics.")
set(EJDER_SANITIZE "" CACHE STRING "Sanitizers for core + tests, e.g. 'address', 'undefined', 'address,undefined', 'thread'")

# ======================================================================================
# Core DSP library: pure C++20, no JUCE.
#
#   core/include/ejder/*.h      public headers
#   core/src/*.cpp               shared basics (always built)
#   core/src/<module>/*.cpp      one folder per module (crossover, oversampling, styles, band, modulation, engine ...)
#   core/tests/test_*.cpp        tests of the shared basics
#   core/tests/<module>/         test_*.cpp  -> executable + ctest entry
#                                bench_*.cpp -> executable only (benchmarks / measurement tools)
#
# Every file is picked up by globbing, so adding one never requires editing this file.
# EJDER_CORE_MODULES restricts the build to some modules, which lets several people work on
# different modules at the same time without breaking each other's builds.
# ======================================================================================
file(GLOB EJDER_CORE_SOURCES CONFIGURE_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/core/src/*.cpp")
file(GLOB EJDER_TEST_SOURCES CONFIGURE_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/core/tests/test_*.cpp")
file(GLOB EJDER_BENCH_SOURCES CONFIGURE_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/core/tests/bench_*.cpp")

if(EJDER_CORE_MODULES STREQUAL "none")
    set(EJDER_ACTIVE_MODULES "")
elseif(EJDER_CORE_MODULES)
    set(EJDER_ACTIVE_MODULES ${EJDER_CORE_MODULES})
else()
    file(GLOB ejder_module_dirs LIST_DIRECTORIES true CONFIGURE_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/core/src/*")
    set(EJDER_ACTIVE_MODULES "")
    foreach(dir ${ejder_module_dirs})
        if(IS_DIRECTORY "${dir}")
            get_filename_component(module_name "${dir}" NAME)
            list(APPEND EJDER_ACTIVE_MODULES "${module_name}")
        endif()
    endforeach()
endif()

if(EJDER_STUB_ENGINE)
    list(REMOVE_ITEM EJDER_ACTIVE_MODULES engine)
    file(GLOB ejder_stub_sources CONFIGURE_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/core/stub/*.cpp")
    list(APPEND EJDER_CORE_SOURCES ${ejder_stub_sources})
endif()

foreach(module_name ${EJDER_ACTIVE_MODULES})
    file(GLOB_RECURSE module_sources CONFIGURE_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/core/src/${module_name}/*.cpp")
    file(GLOB module_tests CONFIGURE_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/core/tests/${module_name}/test_*.cpp")
    file(GLOB module_benches CONFIGURE_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/core/tests/${module_name}/bench_*.cpp")
    list(APPEND EJDER_CORE_SOURCES ${module_sources})
    list(APPEND EJDER_TEST_SOURCES ${module_tests})
    list(APPEND EJDER_BENCH_SOURCES ${module_benches})
endforeach()
message(STATUS "Ejder core modules: ${EJDER_ACTIVE_MODULES}  (stub engine: ${EJDER_STUB_ENGINE})")

add_library(ejder_core STATIC ${EJDER_CORE_SOURCES})
target_include_directories(ejder_core PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/core/include")
if(MSVC)
    # clang-cl: its own -Wall means "every warning there is"
    target_compile_options(ejder_core PRIVATE /clang:-Wall -Wextra -Wshadow -Wconversion -Wno-sign-conversion)
    target_compile_definitions(ejder_core PUBLIC _USE_MATH_DEFINES NOMINMAX _CRT_SECURE_NO_WARNINGS)
else()
    target_compile_options(ejder_core PRIVATE -Wall -Wextra -Wpedantic -Wshadow -Wconversion -Wno-sign-conversion)
endif()
if(EJDER_PORTABLE_MATH OR NOT APPLE)
    target_sources(ejder_core PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/core/portable/PortableMath.cpp")
    target_include_directories(ejder_core PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/core/portable")
else()
    target_link_libraries(ejder_core PUBLIC "-framework Accelerate")
endif()
find_package(Threads REQUIRED)
target_link_libraries(ejder_core PUBLIC Threads::Threads)

if(EJDER_SANITIZE)
    target_compile_options(ejder_core PUBLIC -fsanitize=${EJDER_SANITIZE} -fno-omit-frame-pointer -g)
    target_link_options(ejder_core PUBLIC -fsanitize=${EJDER_SANITIZE})
endif()

if(EJDER_BUILD_TESTS)
    enable_testing()
    foreach(test_src ${EJDER_TEST_SOURCES})
        get_filename_component(test_name "${test_src}" NAME_WE)
        add_executable(${test_name} "${test_src}")
        target_link_libraries(${test_name} PRIVATE ejder_core)
        target_include_directories(${test_name} PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/core/tests")
        add_test(NAME ${test_name} COMMAND ${test_name})
        set_tests_properties(${test_name} PROPERTIES TIMEOUT 900)
    endforeach()

    if(NOT APPLE)
        set(EJDER_BENCH_SOURCES "") # the measurement tools compare with Accelerate and ask the Mach kernel
    endif()
    foreach(bench_src ${EJDER_BENCH_SOURCES})
        get_filename_component(bench_name "${bench_src}" NAME_WE)
        add_executable(${bench_name} "${bench_src}")
        target_link_libraries(${bench_name} PRIVATE ejder_core)
        target_include_directories(${bench_name} PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/core/tests")
    endforeach()
endif()

# ======================================================================================
# Plugin (JUCE)
# ======================================================================================
if(EJDER_BUILD_PLUGIN)
    # A local copy (third_party/JUCE, not under version control) or any other JUCE 8 checkout; without
    # one, the version this project was tested with is downloaded.
    set(EJDER_JUCE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/third_party/JUCE" CACHE PATH "Path to a JUCE checkout")
    if(EXISTS "${EJDER_JUCE_DIR}/CMakeLists.txt")
        message(STATUS "Ejder: using JUCE at ${EJDER_JUCE_DIR}")
        add_subdirectory("${EJDER_JUCE_DIR}" "${CMAKE_BINARY_DIR}/JUCE" EXCLUDE_FROM_ALL)
    else()
        message(STATUS "Ejder: no local JUCE found, fetching 8.0.15 from GitHub")
        include(FetchContent)
        FetchContent_Declare(JUCE
            GIT_REPOSITORY https://github.com/juce-framework/JUCE.git
            GIT_TAG 8.0.15
            GIT_SHALLOW TRUE)
        FetchContent_MakeAvailable(JUCE)
    endif()

    juce_add_plugin(Ejder
        PRODUCT_NAME "Ejder"
        COMPANY_NAME "Asynced Labs"
        BUNDLE_ID "com.asyncedlabs.ejder"
        PLUGIN_MANUFACTURER_CODE Vhpl
        PLUGIN_CODE Ejdr
        FORMATS VST3 AU Standalone
        IS_SYNTH FALSE
        NEEDS_MIDI_INPUT FALSE
        NEEDS_MIDI_OUTPUT FALSE
        IS_MIDI_EFFECT FALSE
        EDITOR_WANTS_KEYBOARD_FOCUS TRUE
        NEEDS_WEB_BROWSER FALSE
        NEEDS_CURL FALSE
        VST3_CATEGORIES Fx Distortion
        AU_MAIN_TYPE kAudioUnitType_Effect
        MICROPHONE_PERMISSION_ENABLED TRUE
        MICROPHONE_PERMISSION_TEXT "Ejder (standalone) processes audio from your input device."
        COPY_PLUGIN_AFTER_BUILD ${EJDER_COPY_AFTER_BUILD})

    file(GLOB_RECURSE EJDER_PLUGIN_SOURCES CONFIGURE_DEPENDS
         "${CMAKE_CURRENT_SOURCE_DIR}/plugin/Source/*.cpp"
         "${CMAKE_CURRENT_SOURCE_DIR}/plugin/Source/*.mm"
         "${CMAKE_CURRENT_SOURCE_DIR}/plugin/Source/*.h")
    target_sources(Ejder PRIVATE ${EJDER_PLUGIN_SOURCES})
    target_include_directories(Ejder PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/plugin/Source")

    target_compile_definitions(Ejder PUBLIC
        JUCE_WEB_BROWSER=0
        JUCE_USE_CURL=0
        JUCE_VST3_CAN_REPLACE_VST2=0
        JUCE_REPORT_APP_USAGE=0
        JUCE_MODAL_LOOPS_PERMITTED=0
        JUCE_STRICT_REFCOUNTEDPOINTER=1
        EJDER_VERSION_STRING="${PROJECT_VERSION}")

    # Every file dropped into plugin/Assets becomes embedded binary data (namespace EjderAssets,
    # header "EjderAssets.h"). No CMake edit needed.
    file(GLOB EJDER_ASSET_FILES CONFIGURE_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/plugin/Assets/*")
    juce_add_binary_data(EjderAssetData
        HEADER_NAME "EjderAssets.h"
        NAMESPACE EjderAssets
        SOURCES ${EJDER_ASSET_FILES})

    target_link_libraries(Ejder
        PRIVATE
            ejder_core
            EjderAssetData
            juce::juce_audio_utils
            juce::juce_audio_processors
            juce::juce_gui_extra
        PUBLIC
            juce::juce_recommended_config_flags
            juce::juce_recommended_warning_flags)

    # ----------------------------------------------------------------------------------
    # JUCE-based tools: every tools/*.cpp becomes an executable "ejder_<name>" linked
    # against the plugin's shared code (processor + editor + JUCE), so nothing is
    # compiled twice. tools/snapshot.cpp renders the editor to a PNG without a window.
    # ----------------------------------------------------------------------------------
    file(GLOB EJDER_TOOL_SOURCES CONFIGURE_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/tools/*.cpp")
    foreach(tool_src ${EJDER_TOOL_SOURCES})
        get_filename_component(tool_name "${tool_src}" NAME_WE)
        set(tool_target "ejder_${tool_name}")
        add_executable(${tool_target} "${tool_src}")
        target_link_libraries(${tool_target} PRIVATE Ejder ejder_core EjderAssetData)
        target_include_directories(${tool_target} PRIVATE
            $<TARGET_PROPERTY:Ejder,INCLUDE_DIRECTORIES>
            "${CMAKE_CURRENT_SOURCE_DIR}/plugin/Source")
        target_compile_definitions(${tool_target} PRIVATE $<TARGET_PROPERTY:Ejder,COMPILE_DEFINITIONS>)
        if(APPLE)
            target_link_libraries(${tool_target} PRIVATE "-framework CoreFoundation")
        endif()
    endforeach()
endif()
