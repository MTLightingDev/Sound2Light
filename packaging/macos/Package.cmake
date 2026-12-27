# Creates a standalone Sound2Light.app and a DMG, used by the "package_app" target.
# Expects: APP (the built app), OUTPUT_DIR, QT_BIN_DIR, QML_SOURCE_DIR, VERSION, CODESIGN_IDENTITY,
# NOTARY_PROFILE (optional)

include("${CMAKE_CURRENT_LIST_DIR}/../CheckPackage.cmake")

function(run)
    execute_process(COMMAND ${ARGV} RESULT_VARIABLE RESULT OUTPUT_VARIABLE OUTPUT ERROR_VARIABLE OUTPUT)
    if(NOT RESULT EQUAL 0)
        message(FATAL_ERROR "Command failed: ${ARGV}\n${OUTPUT}")
    endif()
endfunction()

# work on a copy, to not change the app that is used for development:
set(STAGE_DIR "${OUTPUT_DIR}/dmg")
set(PACKAGED_APP "${STAGE_DIR}/Sound2Light.app")
file(REMOVE_RECURSE "${STAGE_DIR}")
file(MAKE_DIRECTORY "${STAGE_DIR}")
file(COPY "${APP}" DESTINATION "${STAGE_DIR}")

message(STATUS "Adding Qt libraries, plugins and QML modules")
run("${QT_BIN_DIR}/macdeployqt" "${PACKAGED_APP}" "-qmldir=${QML_SOURCE_DIR}" -verbose=1)
check_package("${PACKAGED_APP}/Contents/Resources/qml")
if(NOT EXISTS "${PACKAGED_APP}/Contents/PlugIns/audio/libqtaudio_coreaudio.dylib")
    message(FATAL_ERROR "Package is incomplete, missing audio plugin")
endif()

# The app only starts on the macOS version that all of its libraries support, so find the highest one.
# Also check that no library outside of the package is used:
set(MINIMUM_MACOS "0")
file(GLOB_RECURSE FILES LIST_DIRECTORIES false "${PACKAGED_APP}/Contents/*")
foreach(FILE IN LISTS FILES)
    if(IS_SYMLINK "${FILE}")
        continue()
    endif()
    execute_process(COMMAND otool -l "${FILE}" OUTPUT_VARIABLE COMMANDS ERROR_QUIET)
    if(NOT COMMANDS MATCHES "Load command")
        continue()
    endif()
    if(COMMANDS MATCHES " minos ([0-9.]+)" AND CMAKE_MATCH_1 VERSION_GREATER MINIMUM_MACOS)
        set(MINIMUM_MACOS "${CMAKE_MATCH_1}")
    endif()
    # only LC_LOAD_DYLIB is relevant, LC_ID_DYLIB is just the name of the library itself:
    string(REGEX MATCHALL "cmd LC_LOAD[A-Z_]*DYLIB[^\n]*\n[^\n]*\n *name [^\n]*" DEPENDENCIES "${COMMANDS}")
    foreach(DEPENDENCY IN LISTS DEPENDENCIES)
        string(REGEX REPLACE ".* name ([^\n]*) \\(offset.*" "\\1" NAME "${DEPENDENCY}")
        if(NOT NAME MATCHES "^(@|/usr/lib/|/System/)")
            message(FATAL_ERROR "Package is not standalone, ${FILE} uses ${NAME}")
        endif()
    endforeach()
endforeach()
if(MINIMUM_MACOS STREQUAL "0")
    message(FATAL_ERROR "Could not find out the required macOS version")
endif()
run(plutil -replace LSMinimumSystemVersion -string "${MINIMUM_MACOS}" "${PACKAGED_APP}/Contents/Info.plist")

# Sparkle only offers an update if this number is higher. UTC, so it never goes back:
string(TIMESTAMP BUILD_NUMBER "%Y%m%d%H%M" UTC)
run(plutil -replace CFBundleVersion -string "${BUILD_NUMBER}" "${PACKAGED_APP}/Contents/Info.plist")

# the licenses require their texts to be part of every copy:
set(SOURCE_DIR "${CMAKE_CURRENT_LIST_DIR}/../..")
file(COPY "${SOURCE_DIR}/LICENSE.txt" "${SOURCE_DIR}/packaging/licenses" DESTINATION "${PACKAGED_APP}/Contents/Resources")
file(COPY "${CMAKE_CURRENT_LIST_DIR}/licenses" DESTINATION "${PACKAGED_APP}/Contents/Resources")

# The debug information refers to files in the build folder, whose path can contain a user name.
# It is not needed in the package, see "Debug symbols" in doc/building.md
run(strip -S "${PACKAGED_APP}/Contents/MacOS/Sound2Light")

# This has to be the last change of the app.
# The default identity "-" creates an ad-hoc signature, this is enough to run the app on Apple Silicon:
message(STATUS "Signing the app")
set(SIGN codesign --force --sign "${CODESIGN_IDENTITY}")
if(CODESIGN_IDENTITY STREQUAL "-")
    run(${SIGN} --deep "${PACKAGED_APP}")
else()
    # Notarization requires the hardened runtime and a time stamp. Everything is signed from the inside out:
    list(APPEND SIGN --options runtime --timestamp)
    set(CONTENTS "${PACKAGED_APP}/Contents")
    file(GLOB_RECURSE LIBRARIES LIST_DIRECTORIES false "${CONTENTS}/*.dylib")
    foreach(LIBRARY IN LISTS LIBRARIES)
        if(NOT IS_SYMLINK "${LIBRARY}")
            run(${SIGN} "${LIBRARY}")
        endif()
    endforeach()
    set(SPARKLE "${CONTENTS}/Frameworks/Sparkle.framework")
    if(EXISTS "${SPARKLE}")
        run(${SIGN} "${SPARKLE}/Versions/B/Autoupdate")
        run(${SIGN} "${SPARKLE}/Versions/B/Updater.app")
        file(GLOB SERVICES "${SPARKLE}/Versions/B/XPCServices/*.xpc")
        foreach(SERVICE IN LISTS SERVICES)
            run(${SIGN} --preserve-metadata=entitlements "${SERVICE}")
        endforeach()
    endif()
    file(GLOB FRAMEWORKS "${CONTENTS}/Frameworks/*.framework")
    foreach(FRAMEWORK IN LISTS FRAMEWORKS)
        run(${SIGN} "${FRAMEWORK}")
    endforeach()
    run(${SIGN} --entitlements "${CMAKE_CURRENT_LIST_DIR}/Sound2Light.entitlements" "${PACKAGED_APP}")
endif()
run(codesign --verify --deep --strict "${PACKAGED_APP}")

# Apple checks the file, then a ticket is attached to TARGET, so that it also opens without internet access.
function(notarize FILE TARGET)
    execute_process(COMMAND xcrun notarytool submit "${FILE}" --keychain-profile "${NOTARY_PROFILE}" --wait --output-format json
        RESULT_VARIABLE RESULT OUTPUT_VARIABLE OUTPUT ERROR_VARIABLE ERRORS)
    if(NOT RESULT EQUAL 0 OR NOT OUTPUT MATCHES "\"status\" *: *\"Accepted\"")
        message(FATAL_ERROR "Not notarized: ${OUTPUT}${ERRORS}\nSee why with: xcrun notarytool log <id> --keychain-profile ${NOTARY_PROFILE}")
    endif()
    run(xcrun stapler staple "${TARGET}")
endfunction()

if(NOTARY_PROFILE)
    message(STATUS "Notarizing the app, this can take some minutes")
    set(UPLOAD "${OUTPUT_DIR}/notarize.zip")
    run(ditto -c -k --sequesterRsrc --keepParent "${PACKAGED_APP}" "${UPLOAD}")
    notarize("${UPLOAD}" "${PACKAGED_APP}")
    file(REMOVE "${UPLOAD}")
    run(spctl --assess --type execute "${PACKAGED_APP}")
endif()

message(STATUS "Creating the DMG")
execute_process(COMMAND lipo -archs "${PACKAGED_APP}/Contents/MacOS/Sound2Light"
    OUTPUT_VARIABLE ARCHS OUTPUT_STRIP_TRAILING_WHITESPACE)
string(REPLACE " " "-" ARCHS "${ARCHS}")
set(DMG "${OUTPUT_DIR}/Sound2Light_${VERSION}_macOS_${ARCHS}.dmg")
file(CREATE_LINK /Applications "${STAGE_DIR}/Applications" SYMBOLIC)
run(hdiutil create -volname Sound2Light -srcfolder "${STAGE_DIR}" -fs HFS+ -format UDZO -ov "${DMG}")
# IDEs follow this link and index all installed applications as part of the project:
file(REMOVE "${STAGE_DIR}/Applications")
if(NOT CODESIGN_IDENTITY STREQUAL "-")
    run(codesign --sign "${CODESIGN_IDENTITY}" --timestamp "${DMG}")
endif()
run(hdiutil verify "${DMG}")
if(NOTARY_PROFILE)
    message(STATUS "Notarizing the DMG")
    notarize("${DMG}" "${DMG}")
    run(spctl --assess --type open --context context:primary-signature "${DMG}")
endif()

message(STATUS "Created ${DMG} (requires macOS ${MINIMUM_MACOS} or later, ${ARCHS})")
