# Creates the MSIX package for the Microsoft Store from the folder made by "package_app".
# Used by the "package_store" target. Needs the Windows SDK. Expects: OUTPUT_DIR, VERSION (x.y.z)

include("${CMAKE_CURRENT_LIST_DIR}/identity.cmake")

if(IDENTITY_NAME AND IDENTITY_PUBLISHER AND PUBLISHER_DISPLAY_NAME)
    if(VERSION MATCHES "^0\\.")
        message(FATAL_ERROR "The Store doesn't accept version ${VERSION}. Set VERSION_STRING in src/versionInfo.h to 1.0.0 or higher.")
    endif()
    if(NOT DISPLAY_NAME)
        message(FATAL_ERROR "Set DISPLAY_NAME in identity.cmake to the name reserved in Partner Center")
    endif()
    set(SUFFIX "Store")
elseif(IDENTITY_NAME OR IDENTITY_PUBLISHER OR PUBLISHER_DISPLAY_NAME)
    message(FATAL_ERROR "Set all values in identity.cmake, or none")
else()
    # The OID marks a package that is meant to be unsigned. Install it as administrator with:
    # Add-AppxPackage -AllowUnsigned <file>
    set(IDENTITY_NAME "Sound2Light.Test")
    set(IDENTITY_PUBLISHER "CN=Sound2Light, OID.2.25.311729368913984317654407730594956997722=1")
    set(PUBLISHER_DISPLAY_NAME "Sound2Light")
    set(DISPLAY_NAME "Sound2Light (Store test)")
    set(SUFFIX "StoreTest")
endif()

file(GLOB KITS "C:/Program Files (x86)/Windows Kits/10/bin/10.*/x64/makeappx.exe")
if(NOT KITS)
    message(FATAL_ERROR "makeappx.exe not found, install the Windows 10 or 11 SDK")
endif()
list(SORT KITS COMPARE NATURAL)
list(GET KITS -1 MAKEAPPX)
get_filename_component(KIT_DIR "${MAKEAPPX}" DIRECTORY)

function(run)
    execute_process(COMMAND ${ARGV} RESULT_VARIABLE RESULT OUTPUT_VARIABLE OUTPUT ERROR_VARIABLE OUTPUT)
    if(NOT RESULT EQUAL 0)
        message(FATAL_ERROR "Command failed: ${ARGV}\n${OUTPUT}")
    endif()
endfunction()

# The index that lets Windows choose the best size of each icon. It is made in a folder of its own,
# because the names of the Qt files could be mistaken for variants of a resource.
set(INDEX_DIR "${OUTPUT_DIR}/store-index")
file(REMOVE_RECURSE "${INDEX_DIR}")
file(COPY "${CMAKE_CURRENT_LIST_DIR}/Assets" DESTINATION "${INDEX_DIR}")
configure_file("${CMAKE_CURRENT_LIST_DIR}/AppxManifest.xml.in" "${INDEX_DIR}/AppxManifest.xml" @ONLY)
set(CONFIG "${OUTPUT_DIR}/priconfig.xml")
run("${KIT_DIR}/makepri.exe" createconfig /cf "${CONFIG}" /dq en-US /o)
# everything belongs into one file, not into separate packages for each size:
file(READ "${CONFIG}" CONTENT)
string(REGEX REPLACE "<packaging>.*</packaging>" "" CONTENT "${CONTENT}")
file(WRITE "${CONFIG}" "${CONTENT}")
run("${KIT_DIR}/makepri.exe" new /pr "${INDEX_DIR}" /cf "${CONFIG}" /mn "${INDEX_DIR}/AppxManifest.xml"
    /of "${OUTPUT_DIR}/resources.pri" /o)

set(STAGE_DIR "${OUTPUT_DIR}/store")
file(REMOVE_RECURSE "${STAGE_DIR}")
file(MAKE_DIRECTORY "${STAGE_DIR}")
file(COPY "${OUTPUT_DIR}/Sound2Light/" DESTINATION "${STAGE_DIR}")
file(COPY "${INDEX_DIR}/" "${OUTPUT_DIR}/resources.pri" DESTINATION "${STAGE_DIR}")
# the manifest requests the Visual C++ runtime instead:
file(GLOB INSTALLERS "${STAGE_DIR}/vc_redist*.exe" "${STAGE_DIR}/vcredist*.exe")
if(INSTALLERS)
    file(REMOVE ${INSTALLERS})
endif()

set(MSIX "${OUTPUT_DIR}/Sound2Light_${VERSION}_${SUFFIX}.msix")
run("${MAKEAPPX}" pack /d "${STAGE_DIR}" /p "${MSIX}" /o)
message(STATUS "Created ${MSIX}")
