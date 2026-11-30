cmake_minimum_required(VERSION 3.5)
project(whycon CXX)

set(CMAKE_CXX_STANDARD 11)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
    set(CMAKE_BUILD_TYPE RelWithDebInfo)
endif()
set(CMAKE_CXX_FLAGS_RELWITHDEBINFO "-O3 -g")

find_package(OpenCV REQUIRED COMPONENTS core imgproc calib3d)

add_executable(whycon
    src/whycon_c/main.cpp
    src/whycon/CWhycon.cpp
    src/whycon/CCircleDetect.cpp
    src/whycon/CRawImage.cpp
    src/whycon/CTimer.cpp
    src/whycon/CTransformation.cpp
    src/whycon/CNecklace.cpp
    )

target_include_directories(whycon PRIVATE include ${OpenCV_INCLUDE_DIRS})
target_link_libraries(whycon ${OpenCV_LIBS})
