# Gives every build of changed code its own build number. From the software-projects standard; keep it the same in every project.
#
#   include(cmake/BuildStamp.cmake)
#   app_build_stamp(MyApp VERSION ${PROJECT_VERSION})            # once, after add_executable
#   app_build_stamp(MyApp VERSION ${PROJECT_VERSION} OPTIONS "updates=${MY_UPDATES}")   # options that change the program
#
# Then #include "BuildStamp.h" in as few files as possible. On a Mac, Info.plist gets CFBundleVersion, AppBuildChannel and
# AppBuildSource too. The stamp is made when building, not when configuring, and stays the same while nothing has changed.
#
# Environment variables, for release scripts:
#   APP_BUILD_CHANNEL          dev (default), alpha.1, beta.2 or release. All but dev need committed code
#   APP_BUILD_NUMBER           UTC time as YYYYMMDDhhmmss, made once per release and given to every platform's build
#   APP_BUILD_ALLOW_MODIFIED   1 to try out a release build with uncommitted changes. Never for one that is given to anyone

if(NOT CMAKE_SCRIPT_MODE_FILE)
  set(APP_BUILD_STAMP_SCRIPT ${CMAKE_CURRENT_LIST_FILE})
  function(app_build_stamp target)
    cmake_parse_arguments(A "" "VERSION;OPTIONS" "" ${ARGN})
    set(dir ${CMAKE_CURRENT_BINARY_DIR}/build-stamp/${target})
    add_custom_target(${target}_build_stamp
      COMMAND ${CMAKE_COMMAND} "-DREPO=${CMAKE_CURRENT_SOURCE_DIR}" "-DOUT=${dir}" "-DVERSION=${A_VERSION}"
        "-DOPTIONS=$<CONFIG> ${CMAKE_OSX_ARCHITECTURES} ${A_OPTIONS}" -P ${APP_BUILD_STAMP_SCRIPT}
      BYPRODUCTS ${dir}/BuildStamp.h COMMENT "Checking the build number" VERBATIM)
    add_dependencies(${target} ${target}_build_stamp)
    target_include_directories(${target} PRIVATE ${dir})
    get_target_property(bundle ${target} MACOSX_BUNDLE)
    if(APPLE AND bundle)
      # Configuring writes a new Info.plist without a build number, so link again after it.
      string(TIMESTAMP now "%Y%m%d%H%M%S" UTC)
      file(WRITE ${dir}/configured.txt "${now}\n")
      set_property(TARGET ${target} APPEND PROPERTY LINK_DEPENDS ${dir}/configured.txt)
      add_custom_command(TARGET ${target} POST_BUILD COMMAND ${CMAKE_COMMAND} "-DOUT=${dir}"
        "-DPLIST=$<TARGET_BUNDLE_CONTENT_DIR:${target}>/Info.plist" -P ${APP_BUILD_STAMP_SCRIPT} VERBATIM)
    endif()
  endfunction()
  return()
endif()

cmake_minimum_required(VERSION 3.20)

# After linking on a Mac: put the stamp into Info.plist.
if(PLIST)
  file(READ ${OUT}/BuildStamp.h header)
  foreach(pair CFBundleVersion=APP_BUILD AppBuildChannel=APP_CHANNEL AppBuildSource=APP_SOURCE)
    string(REPLACE "=" ";" pair ${pair})
    list(GET pair 0 key)
    list(GET pair 1 name)
    string(REGEX MATCH "#define ${name} \"([^\"]*)\"" found "${header}")
    execute_process(COMMAND plutil -replace ${key} -string "${CMAKE_MATCH_1}" ${PLIST} COMMAND_ERROR_IS_FATAL ANY)
  endforeach()
  return()
endif()

set(channel "$ENV{APP_BUILD_CHANNEL}")
if(channel STREQUAL "")
  set(channel dev)
endif()
if(NOT channel MATCHES "^(dev|release|(alpha|beta)\\.[1-9][0-9]*)$")
  message(FATAL_ERROR "APP_BUILD_CHANNEL is \"${channel}\". Use dev, alpha.1, beta.2 or release.")
endif()

# The commit, and the exact files if they differ from it. Uses an index and object folder of its own: nothing is staged or
# written in the repository. CLion's settings don't count.
find_program(GIT git)
set(source unknown)
set(modified FALSE)
function(git result)
  execute_process(COMMAND ${GIT} ${ARGN} WORKING_DIRECTORY ${REPO} OUTPUT_VARIABLE out ERROR_QUIET
    OUTPUT_STRIP_TRAILING_WHITESPACE RESULT_VARIABLE code)
  if(NOT code EQUAL 0)
    set(out "")
  endif()
  set(${result} "${out}" PARENT_SCOPE)
endfunction()
if(GIT)
  git(commit rev-parse --short=7 HEAD)
  git(top rev-parse --show-toplevel)
  git(index rev-parse --git-path index)
  git(objects rev-parse --git-path objects)
  git(head_tree rev-parse HEAD^{tree})
endif()
if(commit)
  get_filename_component(index "${index}" ABSOLUTE BASE_DIR ${REPO})
  get_filename_component(objects "${objects}" ABSOLUTE BASE_DIR ${REPO})
  set(temp ${OUT}/git-temp)
  file(REMOVE_RECURSE ${temp})
  file(MAKE_DIRECTORY ${temp}/objects)
  if(EXISTS ${index})
    file(COPY ${index} DESTINATION ${temp})  # keeps its time, or Git misses an edit made in the same second
  endif()
  set(REPO ${top})
  set(ENV{GIT_INDEX_FILE} ${temp}/index)
  set(ENV{GIT_OBJECT_DIRECTORY} ${temp}/objects)
  set(ENV{GIT_ALTERNATE_OBJECT_DIRECTORIES} ${objects})
  execute_process(COMMAND ${GIT} read-tree --reset HEAD WORKING_DIRECTORY ${REPO} ERROR_QUIET RESULT_VARIABLE a)
  set(paths .)  # Git refuses to exclude a folder that it already ignores
  foreach(d .idea .run)
    execute_process(COMMAND ${GIT} check-ignore -q ${d} WORKING_DIRECTORY ${REPO} RESULT_VARIABLE not_ignored ERROR_QUIET)
    if(not_ignored)
      list(APPEND paths ":(exclude)${d}")
    endif()
  endforeach()
  execute_process(COMMAND ${GIT} add -A -- ${paths} WORKING_DIRECTORY ${REPO} ERROR_QUIET RESULT_VARIABLE b)
  git(tree write-tree)
  file(REMOVE_RECURSE ${temp})
  if(NOT a EQUAL 0 OR NOT b EQUAL 0 OR NOT tree)
    message(FATAL_ERROR "Couldn't identify the source code with Git, so this build can't get a build number.")
  endif()
  set(source ${commit})
  if(NOT tree STREQUAL head_tree)
    set(modified TRUE)
    string(SUBSTRING ${tree} 0 8 tree)
    string(APPEND source ".modified-${tree}")
  endif()
endif()
if(NOT channel STREQUAL "dev" AND NOT "$ENV{APP_BUILD_ALLOW_MODIFIED}" STREQUAL "1")
  if(modified)
    message(FATAL_ERROR "A ${channel} build needs committed code, and there are uncommitted changes.")
  elseif(source STREQUAL "unknown")
    message(FATAL_ERROR "A ${channel} build needs a Git commit, and none was found.")
  endif()
endif()

set(key "${VERSION}|${channel}|${source}|${OPTIONS}")
set(given "$ENV{APP_BUILD_NUMBER}")
set(old_key "")
set(old_number "")
if(EXISTS ${OUT}/BuildStamp.h AND EXISTS ${OUT}/key.txt)
  file(READ ${OUT}/key.txt old_key)
  file(READ ${OUT}/BuildStamp.h header)
  string(REGEX MATCH "#define APP_BUILD \"([0-9]+)\"" found "${header}")
  set(old_number ${CMAKE_MATCH_1})
endif()
if(given)
  if(NOT given MATCHES "^20[0-9][0-9][01][0-9][0-3][0-9][0-2][0-9][0-5][0-9][0-5][0-9]$")
    message(FATAL_ERROR "APP_BUILD_NUMBER is \"${given}\". Use the UTC time as YYYYMMDDhhmmss: date -u +%Y%m%d%H%M%S")
  endif()
  if(given STREQUAL old_number AND NOT key STREQUAL old_key)
    message(FATAL_ERROR "Build number ${given} already belongs to other code (${old_key}). Make a new one.")
  endif()
  set(number ${given})
else()
  string(TIMESTAMP number "%Y%m%d%H%M%S" UTC)
endif()
if(key STREQUAL old_key AND NOT source STREQUAL "unknown" AND (NOT given OR given STREQUAL old_number))
  return()  # nothing changed
endif()
while(NOT given AND number STREQUAL old_number)  # never the same twice
  execute_process(COMMAND ${CMAKE_COMMAND} -E sleep 1)
  string(TIMESTAMP number "%Y%m%d%H%M%S" UTC)
endwhile()

set(is_release 0)
set(suffix "-${channel}")
if(channel STREQUAL "release")
  set(is_release 1)
  set(suffix "")
endif()
file(WRITE ${OUT}/BuildStamp.h "// Made by BuildStamp.cmake. Don't edit, and don't add to Git.
#pragma once
#define APP_VERSION \"${VERSION}\"
#define APP_CHANNEL \"${channel}\"
#define APP_IS_RELEASE ${is_release}
#define APP_BUILD \"${number}\"  // the UTC time of the build
#define APP_SOURCE \"${source}\"
#define APP_FULL_VERSION \"${VERSION}${suffix}+${number}.${source}\"
")
file(WRITE ${OUT}/key.txt "${key}")
message(STATUS "Build ${VERSION}${suffix}+${number}.${source}")
