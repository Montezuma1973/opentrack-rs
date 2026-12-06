add_executable(opentrack-gen-profiles gen_profiles.cpp)
target_link_libraries(opentrack-gen-profiles PRIVATE opentrack-options Qt6::Core)
target_include_directories(opentrack-gen-profiles PRIVATE "${CMAKE_SOURCE_DIR}")
