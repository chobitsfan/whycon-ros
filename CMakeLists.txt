cmake_minimum_required(VERSION 3.5)
project(whycon C)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
    set(CMAKE_BUILD_TYPE RelWithDebInfo)
endif()
set(CMAKE_C_FLAGS_RELWITHDEBINFO "-O3 -g")

add_executable(whycon
    src/whycon_c/main.c
    src/whycon/whycon.c
    src/whycon/circle_detect.c
    src/whycon/necklace.c
    src/whycon/transformation.c
    )

target_include_directories(whycon PRIVATE include)
target_link_libraries(whycon m)
