// metal_context.h — macOS only: a CAMetalLayer on the GLFW window, the ImGui
// Metal backend, and one command buffer per frame. Adapted from
// digitwin-moments (src/app/metal_context.mm), which follows red's
// metal_context.mm.
#pragma once
#ifdef __APPLE__

struct GLFWwindow;

// Device, command queue and a layer attached to the window's content view.
void metal_init(GLFWwindow *window);
// ImGui_ImplMetal_Init on the device.
void metal_init_imgui();
// Takes the frame's drawable and opens its command buffer, then
// ImGui_ImplMetal_NewFrame. False when there is no drawable (e.g. a zero
// sized window): the frame is then not drawn.
bool metal_begin_frame(int fb_width, int fb_height);
// Draws ImGui's draw data, presents and commits. A no-op after a failed
// metal_begin_frame.
void metal_end_frame();
// Waits for the GPU and shuts the ImGui backend down.
void metal_cleanup();

void *metal_device(); // id<MTLDevice>
void *metal_queue();  // id<MTLCommandQueue>, shared with the scene renderer

#endif
