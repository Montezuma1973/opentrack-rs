include_guard(GLOBAL)
include(GetGitRevisionDescription)

set(_ver_src_file "${CMAKE_SOURCE_DIR}/VERSION.txt")
set(OPENTRACK_FILE_VERSION "")
if(EXISTS "${_ver_src_file}")
    file(READ "${_ver_src_file}" OPENTRACK_FILE_VERSION)
    string(STRIP "${OPENTRACK_FILE_VERSION}" OPENTRACK_FILE_VERSION)
endif()

find_package(Git QUIET)
if(GIT_FOUND)
    git_describe(OPENTRACK_COMMIT --tags --always)
    get_git_head_revision(_git_refspec _git_hash)
endif()

if(NOT "${OPENTRACK_FILE_VERSION}" STREQUAL "")
    string(FIND "${OPENTRACK_COMMIT}" "${OPENTRACK_FILE_VERSION}" _ver_match_idx)
    if(NOT _ver_match_idx EQUAL 0)
        if(_git_hash AND NOT "${_git_hash}" STREQUAL "GITDIR-NOTFOUND")
            string(SUBSTRING "${_git_hash}" 0 8 _git_short)
            set(OPENTRACK_COMMIT "${OPENTRACK_FILE_VERSION}-${_git_short}")
        else()
            set(OPENTRACK_COMMIT "${OPENTRACK_FILE_VERSION}")
        endif()
    endif()
endif()

set(_ver_content "#define OPENTRACK_VERSION \"${OPENTRACK_COMMIT}\"")
set(_ver_file "${CMAKE_BINARY_DIR}/opentrack-version.hxx")
set(_ver_old "")
if(EXISTS "${_ver_file}")
    file(READ "${_ver_file}" _ver_old)
endif()
if(NOT (_ver_old STREQUAL _ver_content))
    file(WRITE "${_ver_file}" "${_ver_content}")
endif()

set(version-string "\
#ifdef __cplusplus
extern \"C\"
#else
extern
#endif

const char* const opentrack_version;
const char* const opentrack_version = \"${OPENTRACK_COMMIT}\";
")

set(file "${CMAKE_CURRENT_BINARY_DIR}/version.cpp")
set(crapola-ver)
if(EXISTS "${file}")
    file(READ "${file}" crapola-ver)
endif()

if(NOT (crapola-ver STREQUAL version-string))
    file(WRITE "${file}" "${version-string}")
endif()

add_library(opentrack-version STATIC "${file}")

if(NOT MSVC)
    target_compile_options(opentrack-version PRIVATE -fno-lto)
endif()
