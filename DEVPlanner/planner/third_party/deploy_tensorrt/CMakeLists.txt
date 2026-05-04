cmake_minimum_required(VERSION 3.16)
project(devdiffusion_trt_deploy LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(CUDA REQUIRED)

find_path(TENSORRT_INCLUDE_DIR NvInfer.h
    HINTS ${TENSORRT_ROOT} $ENV{TENSORRT_ROOT}
    PATHS /usr /usr/local /usr/include/x86_64-linux-gnu /usr/local/include
    PATH_SUFFIXES include)

find_library(TENSORRT_LIB nvinfer
    HINTS ${TENSORRT_ROOT} $ENV{TENSORRT_ROOT}
    PATHS /usr/lib /usr/lib/x86_64-linux-gnu /usr/local/lib /usr/local/lib64
    PATH_SUFFIXES lib lib64)

find_library(TENSORRT_PLUGIN_LIB nvinfer_plugin
    HINTS ${TENSORRT_ROOT} $ENV{TENSORRT_ROOT}
    PATHS /usr/lib /usr/lib/x86_64-linux-gnu /usr/local/lib /usr/local/lib64
    PATH_SUFFIXES lib lib64)

find_library(TENSORRT_ONNXPARSER_LIB nvonnxparser
    HINTS ${TENSORRT_ROOT} $ENV{TENSORRT_ROOT}
    PATHS /usr/lib /usr/lib/x86_64-linux-gnu /usr/local/lib /usr/local/lib64
    PATH_SUFFIXES lib lib64)

if(NOT TENSORRT_INCLUDE_DIR)
    message(FATAL_ERROR "TensorRT include path not found (NvInfer.h). Set TENSORRT_ROOT or install TensorRT dev package.")
endif()
if(NOT TENSORRT_LIB)
    message(FATAL_ERROR "TensorRT library nvinfer not found. Set TENSORRT_ROOT or install TensorRT dev package.")
endif()
if(NOT TENSORRT_PLUGIN_LIB)
    message(FATAL_ERROR "TensorRT library nvinfer_plugin not found. Set TENSORRT_ROOT or install TensorRT dev package.")
endif()
if(NOT TENSORRT_ONNXPARSER_LIB)
    message(FATAL_ERROR "TensorRT library nvonnxparser not found. Set TENSORRT_ROOT or install TensorRT dev package.")
endif()

set(DEVDIFFUSION_TRT_CORE_SOURCES
    src/config.cpp
    src/data_io.cpp
    src/diffusion_scheduler.cpp
    src/trt_engine.cpp
    src/trajectory_sampler.cpp
    src/trajectory_planner.cpp
)

add_library(devdiffusion_trt STATIC ${DEVDIFFUSION_TRT_CORE_SOURCES})

target_include_directories(devdiffusion_trt PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/include
    ${TENSORRT_INCLUDE_DIR}
    ${CUDA_INCLUDE_DIRS}
)

target_link_libraries(devdiffusion_trt PUBLIC
    ${TENSORRT_LIB}
    ${TENSORRT_PLUGIN_LIB}
    ${TENSORRT_ONNXPARSER_LIB}
    ${CUDA_CUDART_LIBRARY}
)

target_compile_options(devdiffusion_trt PRIVATE -Wall -Wextra -Wpedantic)

add_executable(devdiffusion_trt_sample
    src/main.cpp
)

target_link_libraries(devdiffusion_trt_sample PRIVATE devdiffusion_trt)
target_compile_options(devdiffusion_trt_sample PRIVATE -Wall -Wextra -Wpedantic)
