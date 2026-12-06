# FindRealSense2.cmake
# Locates Intel RealSense SDK 2.0 (librealsense2) headers, import library, and DLL on Windows.

set(SDK_REALSENSE2 "" CACHE PATH "Root directory of Intel RealSense SDK 2.0")

set(_rs2_hints "")
if(SDK_REALSENSE2)
    list(APPEND _rs2_hints "${SDK_REALSENSE2}")
endif()
if(DEFINED ENV{SDK_REALSENSE2} AND NOT "$ENV{SDK_REALSENSE2}" STREQUAL "")
    list(APPEND _rs2_hints "$ENV{SDK_REALSENSE2}")
endif()
if(DEFINED ENV{REALSENSE2_DIR} AND NOT "$ENV{REALSENSE2_DIR}" STREQUAL "")
    list(APPEND _rs2_hints "$ENV{REALSENSE2_DIR}")
endif()
if(DEFINED ENV{USERPROFILE} AND NOT "$ENV{USERPROFILE}" STREQUAL "")
    file(TO_CMAKE_PATH "$ENV{USERPROFILE}" _userprof_cmake)
    list(APPEND _rs2_hints
        "${_userprof_cmake}/OneDrive/Documents/RealSense SDK 2.0"
        "${_userprof_cmake}/Documents/RealSense SDK 2.0"
    )
endif()
list(APPEND _rs2_hints
    "C:/Program Files (x86)/Intel RealSense SDK 2.0"
    "C:/Program Files/Intel RealSense SDK 2.0"
    "C:/Program Files (x86)/RealSense SDK 2.0"
    "C:/Program Files/RealSense SDK 2.0"
)

find_path(RealSense2_INCLUDE_DIR
    NAMES librealsense2/rs.hpp
    HINTS ${_rs2_hints}
    PATH_SUFFIXES include
)

find_file(RealSense2_LIBRARY
    NAMES realsense2.lib librealsense2.so librealsense2.dylib
    HINTS ${_rs2_hints}
    PATH_SUFFIXES lib/x64 lib lib64
)

if(WIN32)
    find_file(RealSense2_RUNTIME
        NAMES realsense2.dll
        HINTS ${_rs2_hints}
        PATH_SUFFIXES bin/x64 bin lib/x64 lib
    )
else()
    set(RealSense2_RUNTIME "${RealSense2_LIBRARY}")
endif()

include(FindPackageHandleStandardArgs)
find_package_handle_standard_args(RealSense2 DEFAULT_MSG
    RealSense2_INCLUDE_DIR RealSense2_LIBRARY RealSense2_RUNTIME)

if(RealSense2_FOUND AND NOT TARGET realsense2::realsense2)
    add_library(realsense2::realsense2 SHARED IMPORTED)
    set_target_properties(realsense2::realsense2 PROPERTIES
        INTERFACE_INCLUDE_DIRECTORIES "${RealSense2_INCLUDE_DIR}"
        IMPORTED_IMPLIB "${RealSense2_LIBRARY}"
        IMPORTED_LOCATION "${RealSense2_RUNTIME}"
    )
endif()

mark_as_advanced(RealSense2_INCLUDE_DIR RealSense2_LIBRARY RealSense2_RUNTIME)
