cmake_minimum_required(VERSION 3.16)

add_library(tools OBJECT 
    exiter.cpp
    ransac_sine_fitter.cpp
    plotter.cpp
    recorder.cpp
    pid.cpp
    crc.cpp
)
target_link_libraries(tools PUBLIC sp_vision_core)
