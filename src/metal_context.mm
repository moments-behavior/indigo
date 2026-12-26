// metal_context.mm — see metal_context.h.
#import <Cocoa/Cocoa.h>
#import <Metal/Metal.h>
#import <QuartzCore/CAMetalLayer.h>

#define GLFW_EXPOSE_NATIVE_COCOA
#define GLFW_INCLUDE_NONE
#include <GLFW/glfw3.h>
#include <GLFW/glfw3native.h>

#include "imgui.h"
#include "imgui_impl_metal.h"
#include "metal_context.h"

#include <stdio.h>
#include <stdlib.h>

@interface IndigoMetalCtx : NSObject
@property(nonatomic, strong) id<MTLDevice> device;
@property(nonatomic, strong) id<MTLCommandQueue> queue;
@property(nonatomic, strong) CAMetalLayer *layer;
@property(nonatomic, strong) id<CAMetalDrawable> drawable;
@property(nonatomic, strong) MTLRenderPassDescriptor *rpd;
@property(nonatomic, strong) id<MTLCommandBuffer> cmd;
@end
@implementation IndigoMetalCtx
@end

static IndigoMetalCtx *g = nil;

void metal_init(GLFWwindow *window) {
    @autoreleasepool {
        g = [[IndigoMetalCtx alloc] init];
        g.device = MTLCreateSystemDefaultDevice();
        if (!g.device) {
            fprintf(stderr, "[metal] no Metal device\n");
            exit(EXIT_FAILURE);
        }
        g.queue = [g.device newCommandQueue];
        NSWindow *nswin = glfwGetCocoaWindow(window);
        g.layer = [CAMetalLayer layer];
        g.layer.device = g.device;
        g.layer.pixelFormat = MTLPixelFormatBGRA8Unorm;
        g.layer.framebufferOnly = YES;
        nswin.contentView.layer = g.layer;
        nswin.contentView.wantsLayer = YES;
        g.layer.contentsScale =
            nswin.screen ? nswin.screen.backingScaleFactor : 1.0;
        g.layer.drawableSize = [nswin.contentView
            convertSizeToBacking:nswin.contentView.bounds.size];
    }
}

void metal_init_imgui() { ImGui_ImplMetal_Init(g.device); }

bool metal_begin_frame(int fb_width, int fb_height) {
    if (fb_width <= 0 || fb_height <= 0)
        return false;
    // The main loop has no autorelease pool of its own: without this one the
    // drawable, pass descriptor and command buffer of every frame leak. The
    // globals keep strong references, so draining the pool here is safe.
    @autoreleasepool {
        if ((int)g.layer.drawableSize.width != fb_width ||
            (int)g.layer.drawableSize.height != fb_height)
            g.layer.drawableSize = CGSizeMake(fb_width, fb_height);
        g.drawable = [g.layer nextDrawable];
        if (!g.drawable)
            return false;
        g.rpd = [MTLRenderPassDescriptor renderPassDescriptor];
        g.rpd.colorAttachments[0].texture = g.drawable.texture;
        g.rpd.colorAttachments[0].loadAction = MTLLoadActionClear;
        g.rpd.colorAttachments[0].clearColor =
            MTLClearColorMake(0.0, 0.0, 0.0, 1.0);
        g.rpd.colorAttachments[0].storeAction = MTLStoreActionStore;
        g.cmd = [g.queue commandBuffer];
        ImGui_ImplMetal_NewFrame(g.rpd);
    }
    return true;
}

void metal_end_frame() {
    @autoreleasepool {
        if (!g.cmd)
            return;
        id<MTLRenderCommandEncoder> enc =
            [g.cmd renderCommandEncoderWithDescriptor:g.rpd];
        ImGui_ImplMetal_RenderDrawData(ImGui::GetDrawData(), g.cmd, enc);
        [enc endEncoding];
        [g.cmd presentDrawable:g.drawable];
        [g.cmd commit];
        g.cmd = nil;
        g.drawable = nil;
        g.rpd = nil;
    }
}

void metal_cleanup() {
    @autoreleasepool {
        // ImGui_ImplMetal_RenderDrawData registers a completion handler on each
        // frame's command buffer that dispatches a block to the main queue. If
        // the backend is shut down before that block runs, it touches freed
        // memory. So: let the GPU finish, drain the main queue, then shut down.
        id<MTLCommandBuffer> flush = [g.queue commandBuffer];
        [flush commit];
        [flush waitUntilCompleted];
        for (int i = 0; i < 10; i++)
            CFRunLoopRunInMode(kCFRunLoopDefaultMode, 0.02, false);
        ImGui_ImplMetal_Shutdown();
        g = nil;
    }
}

void *metal_device() { return (__bridge void *)g.device; }
void *metal_queue() { return (__bridge void *)g.queue; }
