cmake_minimum_required(VERSION 3.16)

project(FillingLine VERSION 1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(PkgConfig REQUIRED)
pkg_check_modules(MODBUS REQUIRED libmodbus)

file(GLOB_RECURSE SRC_FILES CONFIGURE_DEPENDS
    ${CMAKE_SOURCE_DIR}/src/*.cpp
)

add_executable(${PROJECT_NAME}
    ${SRC_FILES}
    main.cpp
)

target_include_directories(${PROJECT_NAME}
    PRIVATE
        ${CMAKE_SOURCE_DIR}/include
        ${MODBUS_INCLUDE_DIRS}
)

target_link_libraries(${PROJECT_NAME}
    PRIVATE
        ${MODBUS_LIBRARIES}
        pthread
)

target_compile_options(${PROJECT_NAME}
    PRIVATE
        ${MODBUS_CFLAGS_OTHER}
)

target_link_directories(${PROJECT_NAME}
    PRIVATE
        ${MODBUS_LIBRARY_DIRS}
)