cmake_minimum_required(VERSION 3.24)
project(Enginio2D LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# The physics core runs at audio rate: an unoptimised build will not keep up.
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
    set(CMAKE_BUILD_TYPE RelWithDebInfo CACHE STRING "" FORCE)
endif()
if(MSVC)
    add_compile_options(/EHsc $<$<CONFIG:Debug>:/O2>)
else()
    # Same reason on clang/gcc: CLion's default cmake-build-debug is Debug, and
    # at -O0 the audio thread underruns. -O2 keeps -g usable for stepping.
    add_compile_options($<$<CONFIG:Debug>:-O2>)
endif()

# `ctest` runs the preset regression harness (see tools/validate.cpp).
enable_testing()

# SFML's package config only exports Debug and Release. Without these maps,
# RelWithDebInfo/MinSizeRel silently fall back to the Debug import, which links
# a /MD executable against /MDd SFML - the mismatch shows up as a debug-CRT
# assertion inside the first SFML call that crosses the DLL boundary.
set(CMAKE_MAP_IMPORTED_CONFIG_RELWITHDEBINFO Release "")
set(CMAKE_MAP_IMPORTED_CONFIG_MINSIZEREL Release "")

# Prebuilt SFML is vendored for Windows in deps/SFML and for Apple Silicon in
# deps/SFML-macos. An Intel Mac or Linux installs its own build there, or
# passes SFML_DIR (see README).
if(WIN32)
    set(SFML_LOCAL_HINT "deps/SFML/lib/cmake/SFML")
else()
    set(SFML_LOCAL_HINT "deps/SFML-macos/lib/cmake/SFML")
endif()
find_package(SFML 3.1 REQUIRED COMPONENTS Graphics Audio Window System HINTS "${SFML_LOCAL_HINT}")

add_executable(Enginio2D
        src/app/main.cpp
        src/input/Gamepad.cpp
        src/sim/Engine.cpp
        src/sim/EngineDesign.cpp
        src/sim/JsonScan.cpp
        src/sim/Exercise.cpp
        src/sim/Drivetrain.cpp
        src/sim/Dyno.cpp
        src/audio/EngineSound.cpp
        src/ui/Widgets.cpp
        src/ui/FileBrowser.cpp
        src/ui/Editor.cpp
        src/ui/Strings.cpp
        src/ui/Settings.cpp
)
target_include_directories(Enginio2D PRIVATE src)

# Regression harness: dynos every preset and compares against tools/baselines.txt.
# It needs no window and no audio device, so it can run anywhere.
add_executable(enginio_validate
        tools/validate.cpp
        src/sim/Engine.cpp
        src/sim/EngineDesign.cpp
        src/sim/JsonScan.cpp
        src/sim/Drivetrain.cpp
        src/ui/Strings.cpp
)
target_include_directories(enginio_validate PRIVATE src)
target_link_libraries(Enginio2D PRIVATE SFML::Graphics SFML::Audio SFML::Window SFML::System)

# SFML ships as DLLs on Windows: put them next to the executable. macOS/Linux
# link the SFML libraries via rpath instead, so no copy is needed there.
if(WIN32)
    add_custom_command(TARGET Enginio2D POST_BUILD
            COMMAND ${CMAKE_COMMAND} -E copy_if_different
            $<TARGET_RUNTIME_DLLS:Enginio2D> $<TARGET_FILE_DIR:Enginio2D>
            COMMAND_EXPAND_LISTS)
endif()

add_test(NAME preset_regression
        COMMAND enginio_validate
        WORKING_DIRECTORY ${CMAKE_SOURCE_DIR})
set_tests_properties(preset_regression PROPERTIES TIMEOUT 1800)
