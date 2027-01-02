cmake_minimum_required(VERSION 3.16)

# Supported Macs: Apple Silicon with macOS 26 or later (has to be set before project(), ignored on other systems)
set(CMAKE_OSX_ARCHITECTURES "arm64" CACHE STRING "Architectures to build for on macOS")
set(CMAKE_OSX_DEPLOYMENT_TARGET "26.0" CACHE STRING "Minimum macOS version")

project(Sound2Light VERSION 1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# Enable automatic handling of Qt MOC, UIC, and RCC
set(CMAKE_AUTOMOC ON)
set(CMAKE_AUTORCC ON)
set(CMAKE_AUTOUIC ON)

# Default to Homebrew's Qt5, but respect a path given by the user (-DCMAKE_PREFIX_PATH=...)
if(NOT CMAKE_PREFIX_PATH AND NOT DEFINED ENV{CMAKE_PREFIX_PATH} AND EXISTS "/opt/homebrew/opt/qt@5")
    set(CMAKE_PREFIX_PATH "/opt/homebrew/opt/qt@5")
endif()

# Find Qt5 packages
find_package(Qt5 REQUIRED COMPONENTS
    Core
    Qml
    Quick
    Multimedia
    QuickWidgets
    Network
    Widgets
)

find_package(Threads REQUIRED)

# Source files (all but main.cpp, which is not used by the tests)
set(SOURCES
    src/FFTAnalyzer.cpp
    src/MainController.cpp
    src/MonoAudioBuffer.cpp
    src/QAudioInputWrapper.cpp
    src/ScaledSpectrum.cpp
    src/TestSignal.cpp
    src/TriggerFilter.cpp
    src/OSCParser.cpp
    src/TriggerGenerator.cpp
    src/TriggerGuiController.cpp
    src/TriggerOscParameters.cpp
    src/OSCMessage.cpp
    src/OSCMapping.cpp
    src/OSCNetworkManager.cpp
    src/PlotItem.cpp
    src/BPMDetector.cpp
    src/BPMOscControler.cpp
    src/BPMTapDetector.cpp
    src/DiagnosticLog.cpp
    src/ConsoleFinder.cpp
    src/ConnectionCheck.cpp
    src/UndoHistory.cpp
    src/EffectSync.cpp
    src/SyncController.cpp
    src/BeatTracker.cpp
    src/MessageLog.cpp
    src/AboutInfo.cpp
    third_party/EosSyncKit/src/discovery.cpp
)

# Header files
set(HEADERS
    src/ffft/Array.h
    src/ffft/Array.hpp
    src/ffft/def.h
    src/ffft/DynArray.h
    src/ffft/DynArray.hpp
    src/ffft/FFTReal.h
    src/ffft/FFTReal.hpp
    src/ffft/FFTRealFixLen.h
    src/ffft/FFTRealFixLen.hpp
    src/ffft/FFTRealFixLenParam.h
    src/ffft/FFTRealPassDirect.h
    src/ffft/FFTRealPassDirect.hpp
    src/ffft/FFTRealPassInverse.h
    src/ffft/FFTRealPassInverse.hpp
    src/ffft/FFTRealSelect.h
    src/ffft/FFTRealSelect.hpp
    src/ffft/FFTRealUseTrigo.h
    src/ffft/FFTRealUseTrigo.hpp
    src/ffft/OscSinCos.h
    src/ffft/OscSinCos.hpp
    src/AudioInputInterface.h
    src/BasicFFTInterface.h
    src/FFTAnalyzer.h
    src/FFTRealWrapper.h
    src/MainController.h
    src/MonoAudioBuffer.h
    src/QAudioInputWrapper.h
    src/ScaledSpectrum.h
    src/TestSignal.h
    src/TriggerGeneratorInterface.h
    src/TriggerFilter.h
    src/OSCParser.h
    src/utils.h
    src/TriggerGenerator.h
    src/TriggerGuiController.h
    src/TriggerOscParameters.h
    src/versionInfo.h
    src/OSCMessage.h
    src/OSCMapping.h
    src/OSCNetworkManager.h
    src/PlotItem.h
    src/CircularBuffer.h
    src/BPMDetector.h
    src/BPMOscControler.h
    src/BPMTapDetector.h
    src/DiagnosticLog.h
    src/ConsoleFinder.h
    src/ConnectionCheck.h
    src/UndoHistory.h
    src/EffectSync.h
    src/SyncController.h
    src/BeatTracker.h
    src/MessageLog.h
    src/AboutInfo.h
    third_party/EosSyncKit/include/eossynckit/discovery.h
    third_party/EosSyncKit/src/address_choice.h
    third_party/EosSyncKit/src/slp_questions.h
)

# Resource files
set(RESOURCES
    src/qml.qrc
    src/images.qrc
    src/licenses.qrc
)
if(APPLE)
    list(APPEND RESOURCES src/licenses-macos.qrc)
endif()

# Everything except main() is compiled once and used by both the app and the tests
add_library(Sound2LightCore OBJECT
    ${SOURCES}
    ${HEADERS}
    ${RESOURCES}
)

# Link Qt5 libraries
target_link_libraries(Sound2LightCore PUBLIC
    Qt5::Core
    Qt5::Qml
    Qt5::Quick
    Qt5::Multimedia
    Qt5::QuickWidgets
    Qt5::Network
    Qt5::Widgets
    Threads::Threads
)
if(WIN32)
    # for third_party/EosSyncKit
    target_link_libraries(Sound2LightCore PUBLIC ws2_32 iphlpapi)
    # WSAPoll and inet_pton/inet_ntop need Windows Vista or later, older MinGW defaults to Windows XP
    set_source_files_properties(third_party/EosSyncKit/src/discovery.cpp PROPERTIES COMPILE_DEFINITIONS "NOMINMAX;_WIN32_WINNT=0x0601")
endif()

# Debug symbols for release builds. They are kept apart from the app, see "Debug symbols" in doc/building.md
if(MSVC)
    target_compile_options(Sound2LightCore PUBLIC $<$<CONFIG:Release>:/Zi>)
    # /DEBUG turns the two optimizations off, so they have to be set again
    target_link_options(Sound2LightCore PUBLIC $<$<CONFIG:Release>:/DEBUG> $<$<CONFIG:Release>:/OPT:REF> $<$<CONFIG:Release>:/OPT:ICF>)
elseif(APPLE)
    target_compile_options(Sound2LightCore PUBLIC $<$<CONFIG:Release>:-g>)
endif()

# Include directories
target_include_directories(Sound2LightCore PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/src
    ${CMAKE_CURRENT_SOURCE_DIR}/src/ffft
    ${CMAKE_CURRENT_SOURCE_DIR}/third_party/EosSyncKit/include
)

# Compiler flags
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(Sound2LightCore PUBLIC -Wall)
endif()

# Create the executable
add_executable(${PROJECT_NAME} src/main.cpp)
target_link_libraries(${PROJECT_NAME} PRIVATE Sound2LightCore)

# Tests, run them with "ctest" in the build directory
option(BUILD_TESTING "Build the automated tests" ON)
if(BUILD_TESTING)
    enable_testing()
    add_subdirectory(tests)
endif()

# ------------------------------ Packaging ------------------------------

# The version is only defined in versionInfo.h:
file(STRINGS src/versionInfo.h VERSION_LINE REGEX "VERSION_STRING")
string(REGEX REPLACE ".*\"([0-9.]+)\".*" "\\1" APP_VERSION "${VERSION_LINE}")
string(REGEX MATCH "^[0-9]+\\.[0-9]+\\.[0-9]+" APP_SHORT_VERSION "${APP_VERSION}")
# configure again when the version changes, so that the packages get the new one:
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS src/versionInfo.h)

# Shown in the file properties. The MIT license requires the line of ETC to stay.
set(APP_COPYRIGHT "Copyright (c) 2016 Electronic Theatre Controls, Inc. Copyright (c) 2025 Proactive LLC")

if(APPLE)
    set(APP_ICON ${CMAKE_CURRENT_SOURCE_DIR}/src/images/icons/sound2light.icns)
    target_sources(${PROJECT_NAME} PRIVATE ${APP_ICON})
    set_source_files_properties(${APP_ICON} PROPERTIES MACOSX_PACKAGE_LOCATION Resources)
    set_target_properties(${PROJECT_NAME} PROPERTIES
        MACOSX_BUNDLE TRUE
        MACOSX_BUNDLE_INFO_PLIST ${CMAKE_CURRENT_SOURCE_DIR}/packaging/macos/Info.plist.in
        MACOSX_BUNDLE_BUNDLE_NAME Sound2Light
        MACOSX_BUNDLE_GUI_IDENTIFIER net.proactivellc.sound2light
        MACOSX_BUNDLE_ICON_FILE sound2light.icns
        MACOSX_BUNDLE_SHORT_VERSION_STRING ${APP_SHORT_VERSION}
    )

    # Automatic updates, see src/Updater.h and packaging/macos/release.sh:
    option(ENABLE_UPDATES "This copy updates itself, for releases only" OFF)
    if(ENABLE_UPDATES)
        enable_language(OBJCXX)
        set(UPDATE_URL "" CACHE STRING "Address of the folder with appcast.xml")
        if(NOT UPDATE_URL)
            message(FATAL_ERROR "ENABLE_UPDATES needs UPDATE_URL")
        endif()
        file(STRINGS packaging/macos/sparkle.pub UPDATE_KEY LIMIT_COUNT 1)
        # used in Info.plist.in
        set(UPDATE_SETTINGS "
	<key>SUFeedURL</key>
	<string>${UPDATE_URL}/appcast.xml</string>
	<key>SUPublicEDKey</key>
	<string>${UPDATE_KEY}</string>
	<key>SUEnableAutomaticChecks</key>
	<true/>
	<key>SUAutomaticallyUpdate</key>
	<false/>
	<key>SUScheduledCheckInterval</key>
	<integer>86400</integer>
	<key>SUVerifyUpdateBeforeExtraction</key>
	<true/>")
        set(SPARKLE_DIR ${CMAKE_CURRENT_SOURCE_DIR}/third_party/Sparkle)
        target_sources(${PROJECT_NAME} PRIVATE src/Updater.mm src/Updater.h)
        set_source_files_properties(src/Updater.mm PROPERTIES COMPILE_OPTIONS -fobjc-arc)
        target_compile_definitions(${PROJECT_NAME} PRIVATE ENABLE_UPDATES)
        target_compile_options(${PROJECT_NAME} PRIVATE "-F${SPARKLE_DIR}")
        target_link_options(${PROJECT_NAME} PRIVATE "-F${SPARKLE_DIR}")
        target_link_libraries(${PROJECT_NAME} PRIVATE "-framework Cocoa" "-framework Sparkle")
        set_target_properties(${PROJECT_NAME} PROPERTIES BUILD_RPATH "@executable_path/../Frameworks")
        add_custom_command(TARGET ${PROJECT_NAME} POST_BUILD
            COMMAND ditto ${SPARKLE_DIR}/Sparkle.framework $<TARGET_BUNDLE_CONTENT_DIR:${PROJECT_NAME}>/Frameworks/Sparkle.framework
            VERBATIM
        )
    endif()

    set(NOTARY_PROFILE "" CACHE STRING "Profile of \"notarytool store-credentials\", to have the package notarized by Apple")
    set(CODESIGN_IDENTITY "-" CACHE STRING "Identity used to sign the packaged app, \"-\" for an ad-hoc signature")
    set(PACKAGED_TARGET $<TARGET_BUNDLE_DIR:${PROJECT_NAME}>)
    set(PACKAGE_SCRIPT packaging/macos/Package.cmake)
elseif(WIN32)
    # use the app icon, set the file properties and don't open a console window:
    string(REPLACE "." "," RC_VERSION "${APP_SHORT_VERSION}.0")
    configure_file(packaging/windows/Sound2Light.rc.in ${CMAKE_CURRENT_BINARY_DIR}/Sound2Light.rc @ONLY)
    target_sources(${PROJECT_NAME} PRIVATE ${CMAKE_CURRENT_BINARY_DIR}/Sound2Light.rc)
    set_target_properties(${PROJECT_NAME} PROPERTIES WIN32_EXECUTABLE TRUE)
    set(PACKAGED_TARGET $<TARGET_FILE:${PROJECT_NAME}>)
    set(PACKAGE_SCRIPT packaging/windows/Package.cmake)
endif()

# Gives every build of changed code its own number, for About, the log and Info.plist. See "Build numbers" in doc/building.md
include(cmake/BuildStamp.cmake)
app_build_stamp(${PROJECT_NAME} VERSION ${APP_VERSION} OPTIONS "updates=${ENABLE_UPDATES}")

# "cmake --build <dir> --target package_app" creates a package that includes everything from Qt:
if(PACKAGE_SCRIPT)
    get_target_property(QMAKE_EXECUTABLE Qt5::qmake IMPORTED_LOCATION)
    get_filename_component(QT_BIN_DIR ${QMAKE_EXECUTABLE} DIRECTORY)
    add_custom_target(package_app
        COMMAND ${CMAKE_COMMAND}
            -DAPP=${PACKAGED_TARGET}
            -DOUTPUT_DIR=${CMAKE_CURRENT_BINARY_DIR}/package
            -DQT_BIN_DIR=${QT_BIN_DIR}
            -DQML_SOURCE_DIR=${CMAKE_CURRENT_SOURCE_DIR}/src/qml
            -DVERSION=${APP_VERSION}
            -DCODESIGN_IDENTITY=${CODESIGN_IDENTITY}
            -DNOTARY_PROFILE=${NOTARY_PROFILE}
            -P ${CMAKE_CURRENT_SOURCE_DIR}/${PACKAGE_SCRIPT}
        DEPENDS ${PROJECT_NAME}
        VERBATIM
    )
endif()

# "package_store" creates the package for the Microsoft Store, see packaging/windows/store/README.md:
if(WIN32)
    add_custom_target(package_store
        COMMAND ${CMAKE_COMMAND}
            -DOUTPUT_DIR=${CMAKE_CURRENT_BINARY_DIR}/package
            -DVERSION=${APP_SHORT_VERSION}
            -P ${CMAKE_CURRENT_SOURCE_DIR}/packaging/windows/store/PackageStore.cmake
        VERBATIM
    )
    add_dependencies(package_store package_app)
endif()
