cmake_minimum_required(VERSION 3.10)

project(ikc)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

find_package(glm CONFIG REQUIRED)

find_package(imgui CONFIG REQUIRED)
find_package(glfw3 CONFIG REQUIRED)
find_package(OpenGL REQUIRED)

find_package(OpenSceneGraph REQUIRED COMPONENTS osgDB osgUtil osgViewer)

find_package(glad CONFIG REQUIRED)

add_library(serialib STATIC ${CMAKE_SOURCE_DIR}/deps/serialib/lib/serialib.cpp)
target_link_directories(serialib PUBLIC 
  ${CMAKE_SOURCE_DIR}/deps/serialib/lib/
)

add_subdirectory(${CMAKE_SOURCE_DIR}/deps/sockpp/)

file(GLOB_RECURSE PROJECT_SOURCE ${CMAKE_SOURCE_DIR}/src/*.cc)

add_executable(${PROJECT_NAME} main.cc ${PROJECT_SOURCE})

target_include_directories(${PROJECT_NAME} PRIVATE
  ${CMAKE_SOURCE_DIR}/include/ikc/
  ${CMAKE_SOURCE_DIR}/deps/serialib/lib/
)

target_link_libraries(${PROJECT_NAME} PRIVATE
                                        glm::glm
                                        imgui::imgui
                                        glfw
                                        glad::glad
                                        OpenGL::GL
                                        dwmapi
                                        imm32
                                        osg
                                        osgViewer
                                        osgGA
                                        osgDB
                                        osgText
                                        serialib
                                        Sockpp::sockpp
                                        ${OPENSCENEGRAPH_LIBRARIES}
)

# Copy both target runtime DLLs and GCC compiler runtime DLLs
# this is required by msys2
if(WIN32 AND MINGW)
    add_custom_command(TARGET ${PROJECT_NAME} POST_BUILD
        COMMAND ${CMAKE_COMMAND} -E copy_if_different
            $<TARGET_RUNTIME_DLLS:${PROJECT_NAME}>
            $<TARGET_FILE_DIR:${PROJECT_NAME}>
        COMMAND_EXPAND_LISTS
    )
endif()