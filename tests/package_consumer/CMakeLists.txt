cmake_minimum_required(VERSION 3.20)
project(MANIVECTA_package_consumer LANGUAGES CXX)

find_package(manivecta CONFIG REQUIRED)

add_executable(MANIVECTA_package_consumer main.cpp)
target_link_libraries(MANIVECTA_package_consumer PRIVATE manivecta::manivecta)
target_compile_features(MANIVECTA_package_consumer PRIVATE cxx_std_17)

include(CTest)
if(BUILD_TESTING)
    if(WIN32)
        add_test(NAME manivecta.package_consumer
            COMMAND ${CMAKE_COMMAND} -E env
                "PATH=$<TARGET_FILE_DIR:manivecta::manivecta>;$ENV{PATH}"
                $<TARGET_FILE:MANIVECTA_package_consumer>)
    else()
        add_test(NAME manivecta.package_consumer COMMAND MANIVECTA_package_consumer)
    endif()
endif()
