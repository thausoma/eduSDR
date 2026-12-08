cmake_minimum_required(VERSION 3.16)
project(PlutoGui C CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_BUILD_TYPE Release)

find_package(SoapySDR REQUIRED)
find_package(glfw3 REQUIRED)
find_package(OpenGL REQUIRED)

set(IMGUI_DIR  ${CMAKE_SOURCE_DIR}/../external/imgui)
set(IMPLOT_DIR ${CMAKE_SOURCE_DIR}/../external/implot)

add_executable(pluto_gui
    src/main_gui.cpp
    ${IMGUI_DIR}/imgui.cpp
    ${IMGUI_DIR}/imgui_draw.cpp
    ${IMGUI_DIR}/imgui_tables.cpp
    ${IMGUI_DIR}/imgui_widgets.cpp
    ${IMGUI_DIR}/backends/imgui_impl_glfw.cpp
    ${IMGUI_DIR}/backends/imgui_impl_opengl3.cpp
    ${IMPLOT_DIR}/implot.cpp
    ${IMPLOT_DIR}/implot_items.cpp
)
target_include_directories(pluto_gui PRIVATE ${IMGUI_DIR} ${IMGUI_DIR}/backends ${IMPLOT_DIR})
if(TARGET SoapySDR::SoapySDR)
    target_link_libraries(pluto_gui PRIVATE SoapySDR::SoapySDR glfw OpenGL::GL)
else()
    target_link_libraries(pluto_gui PRIVATE ${SoapySDR_LIBRARIES} glfw OpenGL::GL)
endif()