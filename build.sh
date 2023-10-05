#!/bin/bash



export PATH="/usr/local/cuda/bin:/home/ratan/build/FFmpeg/build/bin/:$PATH"
export LD_LIBRARY_PATH="/usr/local/lib:/usr/local/cuda/lib64:/home/ratan/build/FFmpeg/build/lib/:$LD_LIBRARY_PATH"


mkdir -p targets;
rm -f targets/cbot;
DIR_IMGUI="third_party/imgui"
DIR_ENET="third_party/EnetCsharp"

# g++ -std=c++11 -I./third_party/imgui -I./third_party/imgui/backends -g -Wall -Wformat `pkg-config --cflags glfw3` -c -o targets/imgui.o ./third_party/imgui/imgui.cpp
# g++ -std=c++11 -I./third_party/imgui -I./third_party/imgui/backends -g -Wall -Wformat `pkg-config --cflags glfw3` -c -o targets/imgui_demo.o ./third_party/imgui/imgui_demo.cpp
# g++ -std=c++11 -I./third_party/imgui -I./third_party/imgui/backends -g -Wall -Wformat `pkg-config --cflags glfw3` -c -o targets/imgui_draw.o ./third_party/imgui/imgui_draw.cpp
# g++ -std=c++11 -I./third_party/imgui -I./third_party/imgui/backends -g -Wall -Wformat `pkg-config --cflags glfw3` -c -o targets/imgui_tables.o ./third_party/imgui/imgui_tables.cpp
# g++ -std=c++11 -I./third_party/imgui -I./third_party/imgui/backends -g -Wall -Wformat `pkg-config --cflags glfw3` -c -o targets/imgui_widgets.o ./third_party/imgui/imgui_widgets.cpp
# g++ -std=c++11 -I./third_party/imgui -I./third_party/imgui/backends -g -Wall -Wformat `pkg-config --cflags glfw3` -c -o targets/imgui_impl_glfw.o ./third_party/imgui/backends/imgui_impl_glfw.cpp
# g++ -std=c++11 -I./third_party/imgui -I./third_party/imgui/backends -g -Wall -Wformat `pkg-config --cflags glfw3` -c -o targets/imgui_impl_opengl3.o ./third_party/imgui/backends/imgui_impl_opengl3.cpp
# g++ -std=c++11 -I./third_party/imgui -I./third_party/imgui/backends -g -Wall -Wformat `pkg-config --cflags glfw3` -c -o targets/implot.o ./third_party/imgui/implot.cpp
# g++ -std=c++11 -I./third_party/imgui -I./third_party/imgui/backends -g -Wall -Wformat `pkg-config --cflags glfw3` -c -o targets/implot_items.o ./third_party/imgui/implot_items.cpp


g++ -Ofast -ffast-math -std=c++17 \
    -o targets/*.o \
    -o targets/cbot -I./src/ src/main.cpp \
    -lrtde \
    -pthread \
    -I$DIR_ENET \
    -I./third_party/IconFontCppHeaders \
    -I/usr/local/include/ \
    -I./third_party/imgui -I./third_party/imgui/backends \
    -lGLEW -lGLU -lGL `pkg-config --static --libs glfw3`

./targets/cbot