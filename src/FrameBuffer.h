// FrameBuffer.h
#pragma once
#include "glad/gl.h"

class FrameBuffer {
  public:
    FrameBuffer(int width, int height);
    ~FrameBuffer();

    unsigned int getFrameTexture() const { return texture; }
    void RescaleFrameBuffer(int width, int height);
    void Bind() const;
    void Unbind() const;

    int width() const { return w; }
    int height() const { return h; }

  private:
    unsigned int fbo = 0;
    unsigned int texture = 0;
    unsigned int rbo = 0;
    int w = 0;
    int h = 0;
};
