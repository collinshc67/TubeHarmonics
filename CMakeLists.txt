cmake_minimum_required(VERSION 3.22)

project(TubeHarmonics VERSION 1.0.0 LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# Export macOS Universal Binary support cleanly when requested via CMAKE_OSX_ARCHITECTURES
if(APPLE)
    if(NOT DEFINED CMAKE_OSX_DEPLOYMENT_TARGET OR CMAKE_OSX_DEPLOYMENT_TARGET STREQUAL "")
        set(CMAKE_OSX_DEPLOYMENT_TARGET "11.0" CACHE STRING "Minimum macOS deployment version")
    endif()
endif()

option(TUBEHARMONICS_BUILD_TESTS "Build standalone C++ DSP verification tests" ON)
option(TUBEHARMONICS_COPY_PLUGIN "Automatically copy built AU/VST3 plugins into system plugin folders" ON)
set(TUBEHARMONICS_JUCE_DIR "" CACHE PATH "Optional path to a local JUCE checkout (if empty, JUCE 8.0.15 is fetched via FetchContent)")

# ------------------------------------------------------------------------------
# Pure C++17 DSP core library (zero external dependencies)
# ------------------------------------------------------------------------------
add_library(TubeHarmonicsDSP STATIC
    src/dsp/BiquadFilter.h
    src/dsp/DCBlocker.h
    src/dsp/Oversampler4x.h
    src/dsp/TubeHarmonicEngine.h
    src/dsp/TubeHarmonicEngine.cpp
)

target_include_directories(TubeHarmonicsDSP PUBLIC
    "${CMAKE_CURRENT_SOURCE_DIR}/src"
)

set_target_properties(TubeHarmonicsDSP PROPERTIES
    POSITION_INDEPENDENT_CODE ON
)

# ------------------------------------------------------------------------------
# Standalone DSP & FFT Spectral Verification Tests
# ------------------------------------------------------------------------------
if(TUBEHARMONICS_BUILD_TESTS)
    enable_testing()
    add_executable(TubeHarmonicsTests
        tests/TubeHarmonicsTests.cpp
    )
    target_link_libraries(TubeHarmonicsTests PRIVATE TubeHarmonicsDSP)
    add_test(NAME TubeHarmonicsDSPTests COMMAND TubeHarmonicsTests)
endif()

# ------------------------------------------------------------------------------
# JUCE 8 Audio Plugin (AU + VST3 + Standalone on macOS; VST3 + Standalone elsewhere)
# ------------------------------------------------------------------------------
if(TUBEHARMONICS_JUCE_DIR AND EXISTS "${TUBEHARMONICS_JUCE_DIR}/CMakeLists.txt")
    message(STATUS "Using local JUCE from: ${TUBEHARMONICS_JUCE_DIR}")
    add_subdirectory("${TUBEHARMONICS_JUCE_DIR}" JUCE)
else()
    include(FetchContent)
    message(STATUS "Fetching JUCE 8.0.15 via FetchContent...")
    FetchContent_Declare(
        JUCE
        GIT_REPOSITORY https://github.com/juce-framework/JUCE.git
        GIT_TAG 8.0.15
        GIT_SHALLOW TRUE
    )
    FetchContent_MakeAvailable(JUCE)
endif()

if(APPLE)
    set(TUBEHARMONICS_FORMATS AU VST3 Standalone)
elseif(UNIX)
    set(TUBEHARMONICS_FORMATS VST3 LV2 Standalone)
else()
    set(TUBEHARMONICS_FORMATS VST3 Standalone)
endif()

juce_add_plugin(TubeHarmonics
    COMPANY_NAME "Lokalia Audio"
    BUNDLE_ID "com.lokalia.tubeharmonics"
    IS_SYNTH FALSE
    NEEDS_MIDI_INPUT FALSE
    NEEDS_MIDI_OUTPUT FALSE
    IS_MIDI_EFFECT FALSE
    EDITOR_WANTS_KEYBOARD_FOCUS FALSE
    COPY_PLUGIN_AFTER_BUILD ${TUBEHARMONICS_COPY_PLUGIN}
    PLUGIN_MANUFACTURER_CODE Lkla
    PLUGIN_CODE Tbhx
    FORMATS ${TUBEHARMONICS_FORMATS}
    PRODUCT_NAME "TubeHarmonics"
    AU_MAIN_TYPE kAudioUnitType_Effect
    LV2URI "https://lokalia.audio/plugins/tubeharmonics"
)

juce_add_binary_data(TubeHarmonicsAssets
    SOURCES
        assets/tubes/tube_300b_dark.png
        assets/tubes/tube_300b_lit.png
        assets/tubes/tube_300b_bloom.png
        assets/tubes/tube_el34_dark.png
        assets/tubes/tube_el34_lit.png
        assets/tubes/tube_el34_bloom.png
        assets/tubes/tube_kt88_dark.png
        assets/tubes/tube_kt88_lit.png
        assets/tubes/tube_kt88_bloom.png
        assets/tubes/tube_12ax7_dark.png
        assets/tubes/tube_12ax7_lit.png
        assets/tubes/tube_12ax7_bloom.png
        assets/tubes/tube_2a3_dark.png
        assets/tubes/tube_2a3_lit.png
        assets/tubes/tube_2a3_bloom.png
        assets/tubes/tube_6l6gc_dark.png
        assets/tubes/tube_6l6gc_lit.png
        assets/tubes/tube_6l6gc_bloom.png
        assets/tubes/tube_6sn7_dark.png
        assets/tubes/tube_6sn7_lit.png
        assets/tubes/tube_6sn7_bloom.png
)

set_target_properties(TubeHarmonicsAssets PROPERTIES
    POSITION_INDEPENDENT_CODE ON
)

target_sources(TubeHarmonics PRIVATE
    src/plugin/PluginProcessor.h
    src/plugin/PluginProcessor.cpp
    src/plugin/PluginEditor.h
    src/plugin/PluginEditor.cpp
    src/plugin/TubeLookAndFeel.h
    src/plugin/SpectrumAndCurveDisplay.h
    src/plugin/TubeVisualComponent.h
)

target_compile_definitions(TubeHarmonics PUBLIC
    JUCE_WEB_BROWSER=0
    JUCE_USE_CURL=0
    JUCE_VST3_CAN_REPLACE_VST2=0
    JUCE_DISPLAY_SPLASH_SCREEN=0
)

target_link_libraries(TubeHarmonics
    PRIVATE
        TubeHarmonicsDSP
        TubeHarmonicsAssets
        juce::juce_audio_utils
        juce::juce_dsp
    PUBLIC
        juce::juce_recommended_config_flags
        juce::juce_recommended_lto_flags
        juce::juce_recommended_warning_flags
)
