# Android NDK build of the PerceptX Perception core + JNI bridge.
# In the app module's build.gradle.kts:
#   android { externalNativeBuild { cmake { path = file("<repo>/perception/adapters/android/src/main/cpp/CMakeLists.txt") } } }
cmake_minimum_required(VERSION 3.18)
project(px_perception_android CXX)
set(CMAKE_CXX_STANDARD 17)
set(PX_CORE ${CMAKE_CURRENT_LIST_DIR}/../../../../../core)
file(GLOB PX_SOURCES ${PX_CORE}/src/*.cpp)
add_library(px_perception SHARED ${PX_SOURCES} ${CMAKE_CURRENT_LIST_DIR}/px_jni.cpp)
target_include_directories(px_perception PRIVATE ${PX_CORE}/include)
target_compile_options(px_perception PRIVATE -O2 -fvisibility=hidden)
target_link_libraries(px_perception log)
