// scene_view.h — the "Scene" panel's offscreen render of the MuJoCo scene, one
// implementation per platform behind this interface:
//   scene_view_gl.cpp     (Linux): an OpenGL framebuffer drawn by mjr_render,
//                         as indigo always did.
//   scene_view_metal.mm   (macOS): the scene drawn with Metal from MuJoCo's
//                         abstract visualiser (mjv_updateScene's geoms, lights
//                         and camera); MuJoCo's own renderer is OpenGL, which
//                         macOS deprecates.
#pragma once
#include "imgui.h"
#include "mujoco.h"

struct SceneView;

// Call after the window (and its graphics context) exists.
SceneView *scene_view_create(int width, int height);
void scene_view_destroy(SceneView *sv);

// Renders scn into the view's image, width x height in ImGui units (the Metal
// view renders at the display's pixel density). con: the model's mjrContext,
// used on Linux only (may be null on macOS).
void scene_view_render(SceneView *sv, const mjModel *m, const mjvScene *scn,
                       const mjrContext *con, int width, int height);

// The image for ImGui::Image, and the texture coordinates that show it upright.
ImTextureID scene_view_texture(const SceneView *sv);
void scene_view_uv(ImVec2 &uv0, ImVec2 &uv1);
