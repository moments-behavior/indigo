cmake_minimum_required(VERSION 3.10)

# Set the project name and version
project(Indigo VERSION 1.0)

#set(CMAKE_CXX_COMPILER /usr/bin/g++)
# Specify the C++ standard
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

if(APPLE)
    # macOS: drawn with Metal (src/metal_context.mm, src/scene_view_metal.mm)
    # instead of OpenGL, which macOS deprecates. Dependencies under ~/build, as
    # on Linux: MuJoCo 3.1.6 (mujoco.framework from the macOS release), the
    # rig's ur_rtde 1.5.7 and the Boost it needs (1.86, the last with
    # io_service). Homebrew: glfw enet spdlog.
    enable_language(OBJCXX)
    set(MUJOCO_DIR "$ENV{HOME}/build/mujoco-3.1.6")
    set(MUJOCO_FRAMEWORK "${MUJOCO_DIR}/mujoco.framework")
    set(RTDE_DIR "$ENV{HOME}/build/ur_rtde-install")
    set(BOOST_DIR "$ENV{HOME}/build/boost-1.86")
    foreach(dep "${MUJOCO_FRAMEWORK}" "${RTDE_DIR}/lib/librtde.dylib" "${BOOST_DIR}/include/boost")
        if(NOT EXISTS ${dep})
            message(FATAL_ERROR "macOS build: ${dep} not found (see README, macOS)")
        endif()
    endforeach()
    find_package(PkgConfig REQUIRED)
    pkg_check_modules(GLFW REQUIRED glfw3)
    pkg_check_modules(ENET REQUIRED libenet)
    find_package(spdlog REQUIRED)

    include_directories(
        ./include
        ./third_party/imgui
        ./third_party/imgui/backends
        ./third_party/IconFontCppHeaders
        ./third_party/flatbuffers/include
        ./third_party/ImGuiFileDialog
        ${MUJOCO_FRAMEWORK}/Headers   # "mujoco.h"; <mujoco/...> resolves through -F
        ${RTDE_DIR}/include
        ${BOOST_DIR}/include
        ${GLFW_INCLUDE_DIRS}
        ${ENET_INCLUDE_DIRS}
    )
    set(IMGUI_SOURCES
        ./third_party/imgui/imgui.cpp
        ./third_party/imgui/imgui_draw.cpp
        ./third_party/imgui/imgui_tables.cpp
        ./third_party/imgui/imgui_widgets.cpp
        ./third_party/imgui/backends/imgui_impl_glfw.cpp
        ./third_party/imgui/backends/imgui_impl_metal.mm
        ./third_party/imgui/misc/cpp/imgui_stdlib.cpp
    )
    set(IMBROWSER_SOURCES
        ./third_party/ImGuiFileDialog/ImGuiFileDialog.cpp
    )
    set(SOURCES
        src/indigo.cpp
        src/utility.cpp
        src/global.cpp
        src/robot_gripper.cpp
        src/robot_control.cpp
        src/robot_base.cpp
        src/climb.cpp
        src/curr_utils.cpp
        src/mujoco_helper.cpp
        src/robot_thread.cpp
        src/robot_primitives.cpp
        src/trial_generator.cpp
        src/task_state_machine.cpp
        src/parameters.cpp
        src/network.cpp
        src/metal_context.mm
        src/scene_view_metal.mm
    )
    add_executable(indigo ${SOURCES} ${IMGUI_SOURCES} ${IMBROWSER_SOURCES})
    set_source_files_properties(
        src/metal_context.mm src/scene_view_metal.mm
        ./third_party/imgui/backends/imgui_impl_metal.mm
        PROPERTIES COMPILE_FLAGS "-fobjc-arc")
    target_compile_options(indigo PRIVATE "-F${MUJOCO_DIR}")
    target_link_directories(indigo PRIVATE ${GLFW_LIBRARY_DIRS} ${ENET_LIBRARY_DIRS})
    target_link_libraries(indigo
        "-F${MUJOCO_DIR}" "-framework mujoco"
        ${GLFW_LIBRARIES}
        ${ENET_LIBRARIES}
        "${RTDE_DIR}/lib/librtde.dylib"
        spdlog::spdlog
        "-framework Metal" "-framework QuartzCore" "-framework Cocoa"
        "-framework IOKit" "-framework CoreVideo"
    )
    # find mujoco.framework, librtde and Boost at run time where they were built
    set_target_properties(indigo PROPERTIES
        BUILD_RPATH "${MUJOCO_DIR};${RTDE_DIR}/lib;${BOOST_DIR}/lib")
    target_compile_options(indigo PRIVATE
        -Wall
        -Wformat
        $<$<NOT:$<CONFIG:Debug>>:-g -O3 -ffast-math>
    )
    set_target_properties(indigo PROPERTIES
        RUNTIME_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}
    )
    return()
endif()

# Specify include directories
include_directories(
    ./include
    ./third_party/imgui
    ./third_party/imgui/backends
    ./third_party/IconFontCppHeaders
    ./third_party/flatbuffers/include
    ./third_party/ImGuiFileDialog
    $ENV{HOME}/build/mujoco-3.1.6/include
    $ENV{HOME}/build/mujoco-3.1.6/include/mujoco
    /usr/local/include
)

# Specify source files for compiling ImGui
set(IMGUI_SOURCES
    ./third_party/imgui/imgui.cpp
    ./third_party/imgui/imgui_draw.cpp
    ./third_party/imgui/imgui_tables.cpp
    ./third_party/imgui/imgui_widgets.cpp
    ./third_party/imgui/backends/imgui_impl_glfw.cpp
    ./third_party/imgui/backends/imgui_impl_opengl3.cpp
    ./third_party/imgui/misc/cpp/imgui_stdlib.cpp
)

set(IMBROWSER_SOURCES
    ./third_party/ImGuiFileDialog/ImGuiFileDialog.cpp
)

# Specify source files for the rest of the project
set(SOURCES
    src/indigo.cpp
    src/FrameBuffer.cpp
    src/robot_gripper.cpp
    src/robot_control.cpp
    src/utility.cpp
    src/global.cpp
    src/robot_base.cpp
    src/climb.cpp
    src/curr_utils.cpp
    src/mujoco_helper.cpp
    src/robot_thread.cpp
    src/robot_primitives.cpp
    src/trial_generator.cpp
    src/task_state_machine.cpp
    src/parameters.cpp
    src/network.cpp
    src/scene_view_gl.cpp
    include/glad/gl.cpp
)

# Add executable target
add_executable(indigo ${SOURCES} ${IMGUI_SOURCES} ${IMBROWSER_SOURCES})

# Specify MuJoCo library path directly
set(MUJOCO_LIB_DIR "$ENV{HOME}/build/mujoco-3.1.6/lib")
set(MUJOCO_LIBRARY "${MUJOCO_LIB_DIR}/libmujoco.so")

# Ensure the library exists
if(NOT EXISTS ${MUJOCO_LIBRARY})
    message(FATAL_ERROR "MuJoCo library not found at ${MUJOCO_LIBRARY}")
endif()

# Add the MuJoCo library directory to the linker's search path
link_directories(${MUJOCO_LIB_DIR})

# Link with the MuJoCo library and other required libraries
target_link_libraries(indigo
    ${GLFW_LIBRARIES}
    GLEW
    GLU
    GL
    ${MUJOCO_LIBRARY}
    enet
    rtde
)

# Link additional directories for GLFW
find_package(PkgConfig REQUIRED)
pkg_check_modules(GLFW REQUIRED glfw3)

target_link_libraries(indigo
    ${GLFW_LIBRARIES}
    GLEW
    GLU
    GL
    ${MUJOCO_LIBRARY}
    enet
    rtde
)

# Set compiler flags
target_compile_options(indigo PRIVATE
    -Wall
    -Wformat
    $<$<NOT:$<CONFIG:Debug>>:-g -Ofast -ffast-math>
)

# Set flags for GLFW3 (via pkg-config)
target_compile_options(indigo PRIVATE ${GLFW_CFLAGS})

# Define the output directory for the executable
set_target_properties(indigo PROPERTIES
    RUNTIME_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}
)
