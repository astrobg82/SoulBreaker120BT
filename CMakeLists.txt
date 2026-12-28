cmake_minimum_required(VERSION 3.22)
project(SoulbreakerAmp VERSION 1.0.0)
set(CMAKE_CXX_STANDARD 17)
include(FetchContent)
FetchContent_Declare(juce GIT_REPOSITORY https://github.com/juce-framework/JUCE.git GIT_TAG 8.0.4 GIT_SHALLOW TRUE)
FetchContent_MakeAvailable(juce)
set(FORMATS VST3 Standalone)
# VST2 only if you hold a Steinberg VST2 licence: -DVST2_SDK_PATH=/path/to/vstsdk2.4
if(VST2_SDK_PATH)
  juce_set_vst2_sdk_path(${VST2_SDK_PATH})
  list(APPEND FORMATS VST)
endif()
juce_add_plugin(Amp PRODUCT_NAME "Soulbreaker SB-120" COMPANY_NAME "Soulbreaker"
  PLUGIN_MANUFACTURER_CODE Sbrk PLUGIN_CODE Sb12 FORMATS ${FORMATS}
  NEEDS_MIDI_INPUT TRUE MICROPHONE_PERMISSION_ENABLED TRUE)
juce_add_binary_data(AmpData SOURCES Assets/front.jpg Assets/back.jpg Assets/tube.png Assets/mesh.png)
target_sources(Amp PRIVATE Source/Amp.cpp)
target_compile_definitions(Amp PUBLIC JUCE_WEB_BROWSER=0 JUCE_USE_CURL=0)
target_link_libraries(Amp PRIVATE AmpData juce::juce_audio_utils juce::juce_dsp PUBLIC juce::juce_recommended_config_flags)
