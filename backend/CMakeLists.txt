cmake_minimum_required(VERSION 3.21)

project(robozon_backend LANGUAGES CXX)

include(CTest)

add_library(
  backend_core
  STATIC
  src/backend_response.cpp
  src/http_adapter.cpp
  src/input_adapter.cpp
  src/json_codec.cpp
  src/pipeline.cpp
  src/router.cpp
  src/scheduler.cpp
)

target_include_directories(
  backend_core
  PUBLIC
  ${CMAKE_CURRENT_SOURCE_DIR}/include
)

target_compile_features(backend_core PUBLIC cxx_std_20)

if(MSVC)
  target_compile_options(backend_core PRIVATE /W4 /permissive-)
else()
  target_compile_options(
    backend_core
    PRIVATE
    -Wall
    -Wextra
    -Wpedantic
    -Wconversion
    -Wsign-conversion
  )
endif()

add_executable(backend_smoke src/smoke_main.cpp)
target_link_libraries(backend_smoke PRIVATE backend_core)

if(UNIX AND NOT WIN32)
  add_executable(backend_http_server src/http_main.cpp)
  target_link_libraries(backend_http_server PRIVATE backend_core)
endif()

if(BUILD_TESTING)
  add_executable(backend_tests tests/test_main.cpp)
  target_link_libraries(backend_tests PRIVATE backend_core)
  add_test(NAME backend_tests COMMAND backend_tests)
endif()
