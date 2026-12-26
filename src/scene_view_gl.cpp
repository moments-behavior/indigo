// scene_view_gl.cpp — the OpenGL scene view (Linux): mjr_render into a
// framebuffer. See scene_view.h.
#include "scene_view.h"
#include "FrameBuffer.h"

struct SceneView {
    FrameBuffer fb;
    SceneView(int w, int h) : fb(w, h) {}
};

SceneView *scene_view_create(int width, int height) {
    return new SceneView(width, height);
}

void scene_view_destroy(SceneView *sv) { delete sv; }

void scene_view_render(SceneView *sv, const mjModel *m, const mjvScene *scn,
                       const mjrContext *con, int width, int height) {
    (void)m;
    if (sv->fb.width() != width || sv->fb.height() != height)
        sv->fb.RescaleFrameBuffer(width, height);
    sv->fb.Bind();
    glViewport(0, 0, width, height);
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
    mjrRect view = {0, 0, width, height};
    mjr_render(view, (mjvScene *)scn, con);
    sv->fb.Unbind();
}

ImTextureID scene_view_texture(const SceneView *sv) {
    return (ImTextureID)(intptr_t)sv->fb.getFrameTexture();
}

// OpenGL images are stored bottom row first: flip V to show them upright.
void scene_view_uv(ImVec2 &uv0, ImVec2 &uv1) {
    uv0 = ImVec2(0, 1);
    uv1 = ImVec2(1, 0);
}
