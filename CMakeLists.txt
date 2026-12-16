cmake_minimum_required(VERSION 3.10)


if(NOT WIN32)
  string(ASCII 27 Esc)
  set(ColourReset "${Esc}[m")
  set(ColourBold  "${Esc}[1m")
  set(Red         "${Esc}[31m")
  set(Green       "${Esc}[32m")
  set(Yellow      "${Esc}[33m")
  set(Blue        "${Esc}[34m")
  set(Magenta     "${Esc}[35m")
  set(Cyan        "${Esc}[36m")
  set(White       "${Esc}[37m")
  set(BoldRed     "${Esc}[1;31m")
  set(BoldGreen   "${Esc}[1;32m")
  set(BoldYellow  "${Esc}[1;33m")
  set(BoldBlue    "${Esc}[1;34m")
  set(BoldMagenta "${Esc}[1;35m")
  set(BoldCyan    "${Esc}[1;36m")
  set(BoldWhite   "${Esc}[1;37m")
endif()


if ( ${CMAKE_SOURCE_DIR} STREQUAL ${CMAKE_BINARY_DIR} )
message ("${Red} In-source builds not allowed! Create a build directory and run CMake from there.  ${ColourReset}")
message( FATAL_ERROR "${Red}In-source builds not allowed! Create a build directory and run CMake from there.${ColourReset}" )
exit(1)
endif()

# ──────────────────────────────────────────────────────────────
# Auto-increment version on each build
# ──────────────────────────────────────────────────────────────
set(VERSION_FILE "${CMAKE_SOURCE_DIR}/.version")

# Manually set major, minor, and bugfix versions (you can change these)
set(MAJOR_VERSION 1)
set(MINOR_VERSION 10)
set(BUGFIX_VERSION 32)


# de_common sync check: the vendored submodule must contain the commit
# recorded by this module's gitlink, so an outdated de_common can never
# build silently (e.g. module pulled without 'git submodule update').
# Bypass with -DSKIP_DE_COMMON_CHECK=ON
if (NOT SKIP_DE_COMMON_CHECK)
    find_package(Git QUIET)
    if (GIT_FOUND AND EXISTS "${CMAKE_SOURCE_DIR}/.git")
        execute_process(
            COMMAND ${GIT_EXECUTABLE} ls-tree HEAD -- src/de_common
            WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}
            OUTPUT_VARIABLE DE_COMMON_GITLINK
            OUTPUT_STRIP_TRAILING_WHITESPACE
            ERROR_QUIET)
        string(REGEX MATCH "commit ([0-9a-f]+)" DE_COMMON_MATCH "${DE_COMMON_GITLINK}")
        set(DE_COMMON_REQUIRED_COMMIT "${CMAKE_MATCH_1}")
        if (DE_COMMON_REQUIRED_COMMIT)
            execute_process(
                COMMAND ${GIT_EXECUTABLE} -C ${CMAKE_SOURCE_DIR}/src/de_common
                        merge-base --is-ancestor ${DE_COMMON_REQUIRED_COMMIT} HEAD
                RESULT_VARIABLE DE_COMMON_SYNC_RESULT
                OUTPUT_QUIET ERROR_QUIET)
            if (DE_COMMON_SYNC_RESULT STREQUAL "0")
                message(STATUS "${Green}de_common in sync (contains ${DE_COMMON_REQUIRED_COMMIT})${ColourReset}")
            else()
                message(FATAL_ERROR "${Red}src/de_common does not contain commit ${DE_COMMON_REQUIRED_COMMIT} recorded by this module. Run: git submodule update --init src/de_common  (or -DSKIP_DE_COMMON_CHECK=ON)${ColourReset}")
            endif()
        endif()
    else()
        message(STATUS "${Yellow}de_common sync check skipped (no git metadata)${ColourReset}")
    endif()
endif()


if(EXISTS ${VERSION_FILE})
    file(READ ${VERSION_FILE} CURRENT_VERSION)
    string(STRIP "${CURRENT_VERSION}" CURRENT_VERSION)
    # Extract current version components
    string(REPLACE "." ";" VERSION_LIST ${CURRENT_VERSION})
    list(LENGTH VERSION_LIST LIST_LENGTH)
    if(LIST_LENGTH EQUAL 4)
        list(GET VERSION_LIST 0 STORED_MAJOR)
        list(GET VERSION_LIST 1 STORED_MINOR)
        list(GET VERSION_LIST 2 STORED_BUGFIX)
        list(GET VERSION_LIST 3 STORED_BUILD)
        
        # Check if major, minor, or bugfix version changed
        if(NOT (${STORED_MAJOR} EQUAL ${MAJOR_VERSION} AND ${STORED_MINOR} EQUAL ${MINOR_VERSION} AND ${STORED_BUGFIX} EQUAL ${BUGFIX_VERSION}))
            set(BUILD_VERSION 0)  # Reset build when major/minor/bugfix changes
            message(STATUS "${Yellow}Version changed from ${Green}${STORED_MAJOR}.${STORED_MINOR}.${STORED_BUGFIX}.${STORED_BUILD} ${Yellow}to ${Green}${MAJOR_VERSION}.${MINOR_VERSION}.${BUGFIX_VERSION}${Yellow}, resetting build to 0${ColourReset}")
        else()
            set(BUILD_VERSION ${STORED_BUILD})  # Continue with existing build
        endif()
    else()
        set(BUILD_VERSION 0)  # Default build version
    endif()
else()
    set(BUILD_VERSION 0)  # Default build version
endif()

# Increment build version only for RELEASE builds
IF(CMAKE_BUILD_TYPE MATCHES RELEASE)
    math(EXPR BUILD_VERSION "${BUILD_VERSION} + 1")
    message(STATUS "${Yellow}Incrementing build version for RELEASE build${ColourReset}")
ELSE()
    message(STATUS "${Green}Non-release build - keeping current build version${ColourReset}")
ENDIF()

# Create new version string
set(__APP__VERSION__ "${MAJOR_VERSION}.${MINOR_VERSION}.${BUGFIX_VERSION}.${BUILD_VERSION}")

message(STATUS "${Yellow}Building version: ${Green}${__APP__VERSION__}${ColourReset}")
message(STATUS "${Yellow}To change major/minor/bugfix versions, edit MAJOR_VERSION, MINOR_VERSION, and BUGFIX_VERSION above${ColourReset}")

SET (__APP__VERSION__ "${__APP__VERSION__}")
add_definitions( -D__APP__VERSION__="${__APP__VERSION__}")
project(DE_TRACKER VERSION "${__APP__VERSION__}")


option(DE_ANDROID "Build de_tracker as an Android shared library" OFF)

if(NOT DE_ANDROID)
SET (CMAKE_C_COMPILER /usr/bin/gcc)
SET (CMAKE_CXX_COMPILER /usr/bin/g++)
endif()

#C++ Version
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED True)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
find_package(Threads REQUIRED)

# ──────────────────────────────────────────────────────────────
# Android shared-library build (AN-0204)
# ──────────────────────────────────────────────────────────────
# Gradle drives this file through deNative/src/main/cpp/CMakeLists.txt
# with -DDE_ANDROID=ON -DDE_THIRDPARTY_DIR=<deNative third_party
# out>/<abi>. The phone build reads frames off the frame bus instead of
# V4L2; the NDK OpenCV has no videoio so every VideoCapture path is
# compiled out under DE_ANDROID.
if(DE_ANDROID)
    set(DE_THIRDPARTY_DIR "" CACHE PATH "deNative third_party out/<abi> directory")
    if(NOT DE_THIRDPARTY_DIR)
        message(FATAL_ERROR "${Red}DE_ANDROID requires -DDE_THIRDPARTY_DIR=<third_party out>/<abi>${ColourReset}")
    endif()
    set(OpenCV_DIR ${DE_THIRDPARTY_DIR}/opencv/sdk/native/jni/abi-${ANDROID_ABI})
endif()

# Find OpenCV package
find_package(OpenCV 4.5 REQUIRED )
message(STATUS "${Yellow}OpenCV_INCLUDE_DIRS found: ${Green}${OpenCV_INCLUDE_DIRS}${ColourReset}")


# Define an option for user control over DETAILED_DEBUG
option(DDEBUG "Detailed Debug" OFF) # Default is OFF
# GL-0223: also build de_tracker_sim, the sim-mode tracker module
option(DE_SIM_BUILD "Also build de_tracker_sim, the sim-mode tracker" OFF)


include_directories( ${OpenCV_INCLUDE_DIRS} )



#define default build
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
SET(CMAKE_BUILD_TYPE DEBUG)
ENDIF()


message ("${Yellow}=========================================================================${ColourReset}")
message ("${Yellow}CMAKE_C_COMPILER: ${Green}"  ${CMAKE_C_COMPILER} "${ColourReset}")
message ("${Yellow}CMAKE_CXX_COMPILER: ${Green}" ${CMAKE_CXX_COMPILER} "${ColourReset}")

#deceide debug or release
IF(CMAKE_BUILD_TYPE MATCHES DEBUG)
message("CMAKE_BUILD_TYPE: ${BoldYellow} DEBUG ${ColourReset}")
ELSEIF (CMAKE_BUILD_TYPE MATCHES RELEASE)
message("CMAKE_BUILD_TYPE: ${BoldGreen} RELEASE ${ColourReset}")
ENDIF()

message("OpenCV_VERSION : ${BoldGreen} ${OpenCV_VERSION} ${ColourReset}")


# adding CMAKE_CXX_FLAGS properly
add_compile_options(
  -Wno-return-type
  -Wno-address-of-packed-member
  $<$<CONFIG:DEBUG>:-g3>
  $<$<CONFIG:DEBUG>:-Og>
  $<$<CONFIG:RELEASE>:-O3>
)

# adding DEFINEs
add_compile_definitions(
    $<$<CONFIG:DEBUG>:DEBUG>
    $<$<CONFIG:RELEASE>:RELEASE>
)


# Gather all source files
file(GLOB folder_src "./src/*.cpp")
# main_sim.cpp is the sim-only entry point; the production file list must
# not see it (its DE_EXPECT_SIM(true) marks the boundary if it is).
# The glob may store the path in a form list(REMOVE_ITEM) does not match
# literally, so filter on the file name suffix.
list(FILTER folder_src EXCLUDE REGEX "main_sim\\.cpp$")
file(GLOB folder_tracker "./src/tracker/*.cpp")
# tracker_sim.cpp is sim-only (GL-0224): the production binary must
# carry no CTrackerSim symbol. Same glob-form caveat as main_sim.cpp.
list(FILTER folder_tracker EXCLUDE REGEX "tracker_sim\\.cpp$")
if(DE_ANDROID)
    list(FILTER folder_tracker EXCLUDE REGEX "frame_source_v4l2\\.cpp$")
endif()
file(GLOB folder_uavos "./src/de_common/*.cpp")
file(GLOB folder_uavos1 "./src/de_common/de_databus/*.cpp")
file(GLOB folder_uavos2 "./src/de_common/helpers/*.cpp")
file(GLOB folder_framebus "./src/de_common/de_framebus/*.cpp")
list(FILTER folder_framebus EXCLUDE REGEX "frame_bus_test_producer\\.cpp$")
file(GLOB folder_de_sim "./src/de_common/de_sim/*.cpp")
set(files ${folder_src} ${folder_uavos} ${folder_uavos1} ${folder_uavos2} ${folder_framebus} ${folder_tracker})

set(OUTPUT_DIRECTORY ${PROJECT_SOURCE_DIR}/bin)
file(MAKE_DIRECTORY ${OUTPUT_DIRECTORY})
SET(EXECUTABLE_OUTPUT_PATH ${OUTPUT_DIRECTORY})

if(DE_ANDROID)
# AN-0204: on Android the module is a shared library libde_tracker.so.
# libde_host dlopen's it inside the :de_tracker process and drives it
# through de_module_main / de_module_request_stop (src/main.cpp) - the
# same hosting contract de_comm / de_mavlink / de_perceive / de_precland
# use.
add_library(de_tracker SHARED ${files})
set_target_properties(de_tracker PROPERTIES CXX_VISIBILITY_PRESET hidden)
target_link_libraries(de_tracker Threads::Threads ${OpenCV_LIBS} log)
target_compile_definitions(de_tracker PRIVATE DE_ANDROID)
# pthread_setschedprio needs API 28; minSdk is lower - no-op it the same
# way de_comm and de_mavlink do.
target_compile_options(de_tracker PRIVATE "-Dpthread_setschedprio(t,p)=0")
target_compile_definitions(de_tracker PRIVATE
    $<$<BOOL:${DDEBUG}>:DDEBUG>
)
else()

# Add the executable target and link its libraries
add_executable(OUTPUT_BINARY ${files})
target_link_libraries(OUTPUT_BINARY Threads::Threads ${OpenCV_LIBS})

# Conditionally define DDEBUG based on the DDEBUG option
target_compile_definitions(OUTPUT_BINARY PRIVATE
    $<$<BOOL:${DDEBUG}>:DDEBUG>
)

configure_file(de_tracker.config.module.json ${OUTPUT_DIRECTORY}/de_tracker.config.module.json COPYONLY)

set_target_properties( OUTPUT_BINARY
                PROPERTIES
                    OUTPUT_NAME "de_tracker"
                )
endif()

# GL-0223: de_tracker_sim is the sim build of the same module — the
# shared source list plus main_sim.cpp and the de_common sim layer,
# with DE_SIM_BUILD=1 scoped to this target only.
if(DE_SIM_BUILD)

add_executable( OUTPUT_BINARY_SIM ${files} ${folder_de_sim} "${CMAKE_CURRENT_SOURCE_DIR}/src/main_sim.cpp" "${CMAKE_CURRENT_SOURCE_DIR}/src/tracker/tracker_sim.cpp")

set_target_properties( OUTPUT_BINARY_SIM
                PROPERTIES
                    OUTPUT_NAME "de_tracker_sim"
                )

target_link_libraries(OUTPUT_BINARY_SIM  Threads::Threads ${OpenCV_LIBS})

target_compile_definitions(OUTPUT_BINARY_SIM PRIVATE DE_SIM_BUILD=1)

endif()

# Highlight if DDEBUG or TEST_MODE_NO_HAILO_LINK are enabled
if (DDEBUG)
    message(STATUS "${Red}Option DDEBUG is ENABLED.${ColourReset}")
endif()

message ("${Yellow}=========================================================================${ColourReset}")
message (STATUS "${Yellow}Version              : ${Green}${__APP__VERSION__}${ColourReset}")

# ──────────────────────────────────────────────────────────────
# Build success script and version management
# ──────────────────────────────────────────────────────────────
set(BUILD_SUCCESS_SCRIPT "${CMAKE_BINARY_DIR}/build_success.cmake")
file(WRITE "${BUILD_SUCCESS_SCRIPT}" "")
file(APPEND "${BUILD_SUCCESS_SCRIPT}" "execute_process(COMMAND \"${CMAKE_COMMAND}\" -E echo \"\")\n")
file(APPEND "${BUILD_SUCCESS_SCRIPT}" "execute_process(COMMAND \"${CMAKE_COMMAND}\" -E cmake_echo_color --green --bold \"=========================================================================\")\n")
file(APPEND "${BUILD_SUCCESS_SCRIPT}" "execute_process(COMMAND \"${CMAKE_COMMAND}\" -E cmake_echo_color --green --bold \"BUILD COMPLETED SUCCESSFULLY\")\n")
file(APPEND "${BUILD_SUCCESS_SCRIPT}" "execute_process(COMMAND \"${CMAKE_COMMAND}\" -E cmake_echo_color --cyan --bold \"Version: ${__APP__VERSION__}\")\n")
file(APPEND "${BUILD_SUCCESS_SCRIPT}" "execute_process(COMMAND \"${CMAKE_COMMAND}\" -E cmake_echo_color --cyan --bold \"Build Number: ${BUILD_VERSION}\")\n")
file(APPEND "${BUILD_SUCCESS_SCRIPT}" "execute_process(COMMAND \"${CMAKE_COMMAND}\" -E cmake_echo_color --green --bold \"=========================================================================\")\n")
file(APPEND "${BUILD_SUCCESS_SCRIPT}" "execute_process(COMMAND \"${CMAKE_COMMAND}\" -E echo \"\")\n")

# Write version file directly for RELEASE builds
IF(CMAKE_BUILD_TYPE MATCHES RELEASE)
    file(WRITE "${VERSION_FILE}" "${__APP__VERSION__}")
    message(STATUS "${Yellow}Version written to ${Green}${VERSION_FILE}${Yellow}: ${Green}${__APP__VERSION__}${ColourReset}")
ENDIF()