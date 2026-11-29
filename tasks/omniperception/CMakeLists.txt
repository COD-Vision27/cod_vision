cmake_minimum_required(VERSION 3.16)


find_package(OpenVINO REQUIRED COMPONENTS Runtime)

add_library(omniperception OBJECT 
    perceptron.cpp
)
target_link_libraries(omniperception sp_vision_core io tools)