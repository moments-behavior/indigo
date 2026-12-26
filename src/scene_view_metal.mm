// scene_view_metal.mm — the Metal scene view (macOS). See scene_view.h.
//
// Draws the geoms of the mjvScene that mjv_updateScene filled (so geom groups,
// selection highlighting and every visualisation option behave as with
// mjr_render), lit by the scene's own lights (the model's <light> elements
// and the headlight) with mjr_render's lighting model: per light ambient +
// diffuse + Blinn-Phong specular, attenuation and spot cone, with the shadow
// map of the first light that casts shadows. The background is the skybox
// texture's mean colour. Not drawn: reflections, fog, textures on geoms,
// labels, lines, flexes and skins (indigo's scene has none of them).
// The geometry builders follow digitwin-moments' src/render/renderer_metal.mm.
#import <Metal/Metal.h>
#import <simd/simd.h>

#include "scene_view.h"
#include "metal_context.h"

#include <algorithm>
#include <cmath>
#include <map>
#include <unordered_map>
#include <vector>

// ---------------------------------------------------------------- shaders
static const char *kShader = R"(
#include <metal_stdlib>
using namespace metal;

struct VIn { float3 pos [[attribute(0)]]; float3 nrm [[attribute(1)]]; };
struct Obj { float4x4 model; float4 n0, n1, n2; float4 rgba; float4 mat; };   // mat: specular, shininess (0-1), emission
struct Light { float4 pos; float4 dir; float4 ambient; float4 diffuse; float4 specular; float4 att; float4 spot; };
// pos.w: directional; spot: x cos(cutoff), y exponent, z 1 if a spot cone
struct Frame { float4x4 view_proj; float4x4 light_vp; float4 eye; int4 counts; Light lights[8]; };
// counts: x number of lights, y the light with the shadow map (-1: none), z shadow map size

struct VOut { float4 position [[position]]; float3 nrm; float3 wpos; };

vertex VOut vertex_main(VIn in [[stage_in]], constant Obj &o [[buffer(1)]], constant Frame &f [[buffer(2)]]) {
    VOut out;
    float4 wp = o.model * float4(in.pos, 1.0);
    out.wpos = wp.xyz;
    out.position = f.view_proj * wp;
    out.nrm = float3x3(o.n0.xyz, o.n1.xyz, o.n2.xyz) * in.nrm;
    return out;
}

vertex float4 shadow_vertex(VIn in [[stage_in]], constant Obj &o [[buffer(1)]], constant Frame &f [[buffer(2)]]) {
    return f.light_vp * o.model * float4(in.pos, 1.0);
}

static float shadow_factor(depth2d<float> sm, float4x4 light_vp, float3 wp, float3 N, float size) {
    constexpr sampler s(coord::normalized, filter::linear, address::clamp_to_edge, compare_func::less_equal);
    float4 lp = light_vp * float4(wp + N * 0.003, 1.0);
    float3 p = lp.xyz / lp.w;
    float2 uv = float2(p.x * 0.5 + 0.5, 0.5 - p.y * 0.5);
    if (uv.x < 0.0 || uv.x > 1.0 || uv.y < 0.0 || uv.y > 1.0 || p.z > 1.0) return 1.0;
    float lit = 0.0, texel = 1.0 / size;
    for (int dx = -1; dx <= 1; dx++)
        for (int dy = -1; dy <= 1; dy++)
            lit += sm.sample_compare(s, uv + float2(dx, dy) * texel, p.z - 0.0005);
    return lit / 9.0;
}

fragment float4 fragment_main(VOut in [[stage_in]], constant Obj &o [[buffer(1)]], constant Frame &f [[buffer(2)]],
                              depth2d<float> sm [[texture(0)]], bool front [[front_facing]]) {
    float3 N = normalize(in.nrm);
    if (!front) N = -N;
    float3 V = normalize(f.eye.xyz - in.wpos);
    float3 base = o.rgba.rgb;
    float3 c = o.mat.z * base;                                   // emission
    float shine = max(o.mat.y * 128.0, 1.0);
    for (int i = 0; i < f.counts.x; i++) {
        Light L = f.lights[i];
        float3 Ld; float att = 1.0, spot = 1.0;
        if (L.pos.w > 0.5) Ld = -normalize(L.dir.xyz);
        else {
            float3 d = L.pos.xyz - in.wpos; float dist = length(d); Ld = d / max(dist, 1e-6);
            att = 1.0 / max(L.att.x + L.att.y * dist + L.att.z * dist * dist, 1e-4);
            if (L.spot.z > 0.5) { float cs = dot(-Ld, normalize(L.dir.xyz)); spot = cs >= L.spot.x ? pow(max(cs, 0.0), L.spot.y) : 0.0; }
        }
        float NL = max(dot(N, Ld), 0.0);
        float NH = max(dot(N, normalize(Ld + V)), 0.0);
        float spec = NL > 0.0 ? pow(NH, shine) : 0.0;
        float sh = (i == f.counts.y) ? shadow_factor(sm, f.light_vp, in.wpos, N, (float)f.counts.z) : 1.0;
        c += att * spot * (L.ambient.rgb * base + sh * (L.diffuse.rgb * base * NL + L.specular.rgb * o.mat.x * spec));
    }
    return float4(saturate(c), o.rgba.a);
}
)";

// ---------------------------------------------------------------- geometry
struct Vertex {
    simd_float3 pos;
    simd_float3 nrm;
};
struct Mesh {
    id<MTLBuffer> vb, ib;
    int n_idx = 0, n_vert = 0;
};

static std::vector<uint32_t> grid_indices(int rows, int sectors) {
    std::vector<uint32_t> idx;
    int stride = sectors + 1;
    for (int r = 0; r < rows; r++)
        for (int s = 0; s < sectors; s++) {
            uint32_t a = r * stride + s, b = a + stride;
            idx.insert(idx.end(), {a, b, a + 1, a + 1, b, b + 1});
        }
    return idx;
}
static std::vector<Vertex> unit_sphere(int rings, int sectors) {
    std::vector<Vertex> v;
    for (int r = 0; r <= rings; r++) {
        float phi = M_PI * r / rings;
        for (int s = 0; s <= sectors; s++) {
            float th = 2.0f * M_PI * s / sectors;
            simd_float3 n = {sinf(phi) * cosf(th), sinf(phi) * sinf(th),
                             cosf(phi)};
            v.push_back({n, n});
        }
    }
    return v;
}
// A capsule of the given radius and half length (caps are not stretched, so
// each size gets its own mesh).
static std::vector<Vertex> capsule_mesh(float radius, float half_len,
                                        int rings, int sectors) {
    std::vector<Vertex> v;
    auto ring = [&](float phi, float dz) {
        for (int s = 0; s <= sectors; s++) {
            float th = 2.0f * M_PI * s / sectors;
            simd_float3 n = {sinf(phi) * cosf(th), sinf(phi) * sinf(th),
                             cosf(phi)};
            v.push_back({n * radius + simd_make_float3(0, 0, dz), n});
        }
    };
    for (int r = 0; r <= rings / 2; r++)
        ring(M_PI * r / rings, half_len);
    for (int r = rings / 2; r <= rings; r++)
        ring(M_PI * r / rings, -half_len);
    return v;
}
// Radius 1, z in [-1, 1], with both caps.
static void unit_cylinder(int sectors, std::vector<Vertex> &v,
                          std::vector<uint32_t> &idx) {
    for (int cap = 0; cap < 2; cap++) {
        float z = cap ? -1.f : 1.f;
        for (int s = 0; s <= sectors; s++) {
            float th = 2.0f * M_PI * s / sectors;
            v.push_back({{cosf(th), sinf(th), z}, {cosf(th), sinf(th), 0}});
        }
    }
    idx = grid_indices(1, sectors);
    for (int cap = 0; cap < 2; cap++) {
        float z = cap ? -1.f : 1.f;
        uint32_t centre = (uint32_t)v.size();
        v.push_back({{0, 0, z}, {0, 0, z}});
        for (int s = 0; s <= sectors; s++) {
            float th = 2.0f * M_PI * s / sectors;
            v.push_back({{cosf(th), sinf(th), z}, {0, 0, z}});
        }
        for (int s = 0; s < sectors; s++)
            idx.insert(idx.end(), {centre, centre + 1 + s, centre + 2 + s});
    }
}
static void unit_box(std::vector<Vertex> &v, std::vector<uint32_t> &idx) {
    auto face = [&](simd_float3 n, simd_float3 u, simd_float3 r) {
        uint32_t b = (uint32_t)v.size();
        v.push_back({n + u + r, n});
        v.push_back({n - u + r, n});
        v.push_back({n - u - r, n});
        v.push_back({n + u - r, n});
        idx.insert(idx.end(), {b, b + 1, b + 2, b, b + 2, b + 3});
    };
    simd_float3 X = {1, 0, 0}, Y = {0, 1, 0}, Z = {0, 0, 1};
    face(Z, X, Y);
    face(-Z, -X, Y);
    face(X, Z, Y);
    face(-X, -Z, Y);
    face(Y, X, Z);
    face(-Y, X, -Z);
}

// ---------------------------------------------------------------- state
static const int kMSAA = 4;
static const int kMaxLights = 8;

struct ObjU {
    simd_float4x4 model;
    simd_float4 n0, n1, n2, rgba, mat;
};
struct LightU {
    simd_float4 pos, dir, ambient, diffuse, specular, att, spot;
};
struct FrameU {
    simd_float4x4 view_proj, light_vp;
    simd_float4 eye;
    simd_int4 counts;
    LightU lights[kMaxLights];
};

struct SceneView {
    id<MTLDevice> device;
    id<MTLCommandQueue> queue;
    id<MTLRenderPipelineState> pipeline, shadow_pipeline;
    id<MTLDepthStencilState> depth_write, depth_read;
    id<MTLTexture> color, msaa_color, msaa_depth, shadow_map;
    int width = 0, height = 0, shadow_size = 0;
    Mesh sphere, cylinder, box, quad;
    std::unordered_map<uint64_t, Mesh> capsules;
    std::map<int, Mesh> meshes;
    const mjModel *mesh_model = nullptr;
    simd_float3 clear = {0, 0, 0};
};

static Mesh make_mesh(id<MTLDevice> dev, const std::vector<Vertex> &v,
                      const std::vector<uint32_t> &i) {
    Mesh m;
    m.vb = [dev newBufferWithBytes:v.data()
                            length:v.size() * sizeof(Vertex)
                           options:MTLResourceStorageModeShared];
    if (!i.empty())
        m.ib = [dev newBufferWithBytes:i.data()
                                length:i.size() * sizeof(uint32_t)
                               options:MTLResourceStorageModeShared];
    m.n_idx = (int)i.size();
    m.n_vert = (int)v.size();
    return m;
}

static void make_targets(SceneView *sv, int w, int h) {
    sv->width = w;
    sv->height = h;
    MTLTextureDescriptor *cd = [MTLTextureDescriptor
        texture2DDescriptorWithPixelFormat:MTLPixelFormatBGRA8Unorm
                                     width:w
                                    height:h
                                 mipmapped:NO];
    cd.usage = MTLTextureUsageRenderTarget | MTLTextureUsageShaderRead;
    cd.storageMode = MTLStorageModePrivate;
    sv->color = [sv->device newTextureWithDescriptor:cd];
    MTLTextureDescriptor *md = [MTLTextureDescriptor
        texture2DDescriptorWithPixelFormat:MTLPixelFormatBGRA8Unorm
                                     width:w
                                    height:h
                                 mipmapped:NO];
    md.textureType = MTLTextureType2DMultisample;
    md.sampleCount = kMSAA;
    md.usage = MTLTextureUsageRenderTarget;
    md.storageMode = MTLStorageModePrivate;
    sv->msaa_color = [sv->device newTextureWithDescriptor:md];
    md.pixelFormat = MTLPixelFormatDepth32Float;
    sv->msaa_depth = [sv->device newTextureWithDescriptor:md];
}

static void make_shadow_map(SceneView *sv, int size) {
    sv->shadow_size = size;
    MTLTextureDescriptor *sd = [MTLTextureDescriptor
        texture2DDescriptorWithPixelFormat:MTLPixelFormatDepth32Float
                                     width:size
                                    height:size
                                 mipmapped:NO];
    sd.usage = MTLTextureUsageRenderTarget | MTLTextureUsageShaderRead;
    sd.storageMode = MTLStorageModePrivate;
    sv->shadow_map = [sv->device newTextureWithDescriptor:sd];
}

SceneView *scene_view_create(int width, int height) {
    SceneView *sv = new SceneView();
    sv->device = (__bridge id<MTLDevice>)metal_device();
    sv->queue = (__bridge id<MTLCommandQueue>)metal_queue();
    NSError *err = nil;
    id<MTLLibrary> lib = [sv->device
        newLibraryWithSource:[NSString stringWithUTF8String:kShader]
                     options:nil
                       error:&err];
    if (!lib) {
        fprintf(stderr, "[scene] shader: %s\n",
                err.localizedDescription.UTF8String);
        exit(EXIT_FAILURE);
    }
    MTLVertexDescriptor *vd = [[MTLVertexDescriptor alloc] init];
    vd.attributes[0].format = MTLVertexFormatFloat3;
    vd.attributes[0].offset = offsetof(Vertex, pos);
    vd.attributes[0].bufferIndex = 0;
    vd.attributes[1].format = MTLVertexFormatFloat3;
    vd.attributes[1].offset = offsetof(Vertex, nrm);
    vd.attributes[1].bufferIndex = 0;
    vd.layouts[0].stride = sizeof(Vertex);

    MTLRenderPipelineDescriptor *pd = [[MTLRenderPipelineDescriptor alloc] init];
    pd.vertexFunction = [lib newFunctionWithName:@"vertex_main"];
    pd.fragmentFunction = [lib newFunctionWithName:@"fragment_main"];
    pd.vertexDescriptor = vd;
    pd.colorAttachments[0].pixelFormat = MTLPixelFormatBGRA8Unorm;
    pd.colorAttachments[0].blendingEnabled = YES;
    pd.colorAttachments[0].sourceRGBBlendFactor = MTLBlendFactorSourceAlpha;
    pd.colorAttachments[0].destinationRGBBlendFactor =
        MTLBlendFactorOneMinusSourceAlpha;
    pd.colorAttachments[0].sourceAlphaBlendFactor = MTLBlendFactorOne;
    pd.colorAttachments[0].destinationAlphaBlendFactor =
        MTLBlendFactorOneMinusSourceAlpha;
    pd.depthAttachmentPixelFormat = MTLPixelFormatDepth32Float;
    pd.rasterSampleCount = kMSAA;
    sv->pipeline = [sv->device newRenderPipelineStateWithDescriptor:pd
                                                              error:&err];
    MTLRenderPipelineDescriptor *sp = [[MTLRenderPipelineDescriptor alloc] init];
    sp.vertexFunction = [lib newFunctionWithName:@"shadow_vertex"];
    sp.vertexDescriptor = vd;
    sp.depthAttachmentPixelFormat = MTLPixelFormatDepth32Float;
    if (sv->pipeline)
        sv->shadow_pipeline =
            [sv->device newRenderPipelineStateWithDescriptor:sp error:&err];
    if (!sv->pipeline || !sv->shadow_pipeline) {
        fprintf(stderr, "[scene] pipeline: %s\n",
                err.localizedDescription.UTF8String);
        exit(EXIT_FAILURE);
    }
    MTLDepthStencilDescriptor *dsd = [[MTLDepthStencilDescriptor alloc] init];
    dsd.depthCompareFunction = MTLCompareFunctionLess;
    dsd.depthWriteEnabled = YES;
    sv->depth_write = [sv->device newDepthStencilStateWithDescriptor:dsd];
    dsd.depthWriteEnabled = NO;
    sv->depth_read = [sv->device newDepthStencilStateWithDescriptor:dsd];

    const int rings = 16, sectors = 32;
    sv->sphere = make_mesh(sv->device, unit_sphere(rings, sectors),
                           grid_indices(rings, sectors));
    std::vector<Vertex> v;
    std::vector<uint32_t> i;
    unit_cylinder(sectors, v, i);
    sv->cylinder = make_mesh(sv->device, v, i);
    v.clear();
    i.clear();
    unit_box(v, i);
    sv->box = make_mesh(sv->device, v, i);
    sv->quad = make_mesh(sv->device,
                         {{{-1, -1, 0}, {0, 0, 1}},
                          {{1, -1, 0}, {0, 0, 1}},
                          {{1, 1, 0}, {0, 0, 1}},
                          {{-1, 1, 0}, {0, 0, 1}}},
                         {0, 1, 2, 0, 2, 3});
    make_targets(sv, std::max(width, 1), std::max(height, 1));
    make_shadow_map(sv, 1);
    return sv;
}

void scene_view_destroy(SceneView *sv) {
    if (!sv)
        return;
    @autoreleasepool {
        id<MTLCommandBuffer> fence = [sv->queue commandBuffer];
        [fence commit];
        [fence waitUntilCompleted];
        delete sv; // ARC releases the members
    }
}

ImTextureID scene_view_texture(const SceneView *sv) {
    return (ImTextureID)(intptr_t)(__bridge void *)sv->color;
}

// Metal images are stored top row first: they show upright as they are.
void scene_view_uv(ImVec2 &uv0, ImVec2 &uv1) {
    uv0 = ImVec2(0, 0);
    uv1 = ImVec2(1, 1);
}

// ---------------------------------------------------------------- math
static simd_float4x4 view_matrix(simd_float3 eye, simd_float3 fwd,
                                 simd_float3 up) {
    simd_float3 f = simd_normalize(fwd), s = simd_normalize(simd_cross(f, up)),
                u = simd_cross(s, f);
    simd_float4x4 m;
    m.columns[0] = {s.x, u.x, -f.x, 0};
    m.columns[1] = {s.y, u.y, -f.y, 0};
    m.columns[2] = {s.z, u.z, -f.z, 0};
    m.columns[3] = {-simd_dot(s, eye), -simd_dot(u, eye), simd_dot(f, eye), 1};
    return m;
}
// Off-centre perspective frustum (glFrustum, as mjr_render sets it), Metal
// depth range [0, 1].
static simd_float4x4 frustum_matrix(float l, float r, float b, float t,
                                    float n, float f) {
    simd_float4x4 m = {};
    m.columns[0].x = 2 * n / (r - l);
    m.columns[1].y = 2 * n / (t - b);
    m.columns[2] = {(r + l) / (r - l), (t + b) / (t - b), f / (n - f), -1};
    m.columns[3].z = n * f / (n - f);
    return m;
}
static simd_float4x4 ortho_matrix(float half, float n, float f) {
    simd_float4x4 m = {};
    m.columns[0].x = 1.0f / half;
    m.columns[1].y = 1.0f / half;
    m.columns[2].z = -1.0f / (f - n);
    m.columns[3].z = -n / (f - n);
    m.columns[3].w = 1.0f;
    return m;
}
static simd_float3 up_for(simd_float3 dir) {
    return fabsf(simd_normalize(dir).z) > 0.99f ? simd_make_float3(0, 1, 0)
                                                : simd_make_float3(0, 0, 1);
}

// mjvGeom.mat is row-major world-from-geom. The normal matrix is R * S^-1.
static void geom_matrices(const mjvGeom &g, simd_float3 scale, simd_float3 offset,
                          ObjU &u) {
    simd_float3 c0 = {g.mat[0], g.mat[3], g.mat[6]},
                c1 = {g.mat[1], g.mat[4], g.mat[7]},
                c2 = {g.mat[2], g.mat[5], g.mat[8]};
    simd_float3 p = simd_make_float3(g.pos[0], g.pos[1], g.pos[2]) +
                    c0 * offset.x + c1 * offset.y + c2 * offset.z;
    u.model.columns[0] = simd_make_float4(c0 * scale.x, 0);
    u.model.columns[1] = simd_make_float4(c1 * scale.y, 0);
    u.model.columns[2] = simd_make_float4(c2 * scale.z, 0);
    u.model.columns[3] = simd_make_float4(p, 1);
    u.n0 = simd_make_float4(c0 / scale.x, 0);
    u.n1 = simd_make_float4(c1 / scale.y, 0);
    u.n2 = simd_make_float4(c2 / scale.z, 0);
}

// ---------------------------------------------------------------- model data
static void forget_model(SceneView *sv) {
    sv->meshes.clear();
    sv->mesh_model = nullptr;
}

// The model's background: the mean colour of its skybox texture (black, as
// mjr_render clears, when there is none).
static void set_clear_colour(SceneView *sv, const mjModel *m) {
    sv->clear = simd_make_float3(0, 0, 0);
    for (int t = 0; t < m->ntex; t++) {
        if (m->tex_type[t] != mjTEXTURE_SKYBOX)
            continue;
        const mjtByte *rgb = m->tex_rgb + m->tex_adr[t];
        long n = (long)m->tex_width[t] * m->tex_height[t];
        double sum[3] = {0, 0, 0};
        for (long i = 0; i < n; i++)
            for (int c = 0; c < 3; c++)
                sum[c] += rgb[3 * i + c];
        if (n > 0)
            sv->clear = simd_make_float3(sum[0], sum[1], sum[2]) / (255.0f * n);
        break;
    }
}

static const Mesh *model_mesh(SceneView *sv, const mjModel *m, int mid) {
    if (sv->mesh_model != m) {
        forget_model(sv);
        sv->mesh_model = m;
        set_clear_colour(sv, m);
    }
    auto it = sv->meshes.find(mid);
    if (it != sv->meshes.end())
        return &it->second;
    int nf = m->mesh_facenum[mid], va = m->mesh_vertadr[mid],
        na = m->mesh_normaladr[mid], fa = m->mesh_faceadr[mid];
    std::vector<Vertex> v((size_t)nf * 3);
    for (int f = 0; f < nf; f++) {
        simd_float3 p[3], n[3];
        for (int c = 0; c < 3; c++) {
            int vi = m->mesh_face[3 * (fa + f) + c] + va;
            int ni = m->mesh_facenormal[3 * (fa + f) + c] + na;
            p[c] = simd_make_float3(m->mesh_vert[3 * vi], m->mesh_vert[3 * vi + 1],
                                    m->mesh_vert[3 * vi + 2]);
            n[c] = simd_make_float3(m->mesh_normal[3 * ni],
                                    m->mesh_normal[3 * ni + 1],
                                    m->mesh_normal[3 * ni + 2]);
        }
        // Keep MuJoCo's smoothed normal only where it agrees with the face:
        // smoothing across sharp edges darkens flat plates.
        simd_float3 fn = simd_cross(p[1] - p[0], p[2] - p[0]);
        float len = simd_length(fn);
        fn = len > 0 ? fn / len : simd_make_float3(0, 0, 1);
        for (int c = 0; c < 3; c++)
            v[3 * f + c] = {p[c], simd_dot(n[c], fn) > 0.5f ? n[c] : fn};
    }
    return &sv->meshes.emplace(mid, make_mesh(sv->device, v, {})).first->second;
}

// ---------------------------------------------------------------- render
static void draw_mesh(id<MTLRenderCommandEncoder> enc, const Mesh &mesh,
                      const ObjU &u, bool colour_pass) {
    [enc setVertexBuffer:mesh.vb offset:0 atIndex:0];
    [enc setVertexBytes:&u length:sizeof u atIndex:1];
    if (colour_pass)
        [enc setFragmentBytes:&u length:sizeof u atIndex:1];
    if (mesh.ib)
        [enc drawIndexedPrimitives:MTLPrimitiveTypeTriangle
                        indexCount:mesh.n_idx
                         indexType:MTLIndexTypeUInt32
                       indexBuffer:mesh.ib
                 indexBufferOffset:0];
    else
        [enc drawPrimitives:MTLPrimitiveTypeTriangle
                vertexStart:0
                vertexCount:mesh.n_vert];
}

// Every geom of one kind (opaque or transparent) for one pass.
static void draw_geoms(SceneView *sv, const mjModel *m, const mjvScene *scn,
                       id<MTLRenderCommandEncoder> enc, bool colour_pass,
                       bool transparent_pass) {
    const float big = 10.0f * (float)std::max(m->stat.extent, 1.0);
    for (int i = 0; i < scn->ngeom; i++) {
        const mjvGeom &g = scn->geoms[i];
        if (g.rgba[3] <= 0.0f)
            continue;
        bool transparent = g.rgba[3] < 0.999f;
        if (transparent != transparent_pass)
            continue;
        ObjU u;
        u.rgba = simd_make_float4(g.rgba[0], g.rgba[1], g.rgba[2], g.rgba[3]);
        u.mat = simd_make_float4(g.specular, g.shininess, g.emission, 0);
        const Mesh *mesh = nullptr;
        simd_float3 scale = {1, 1, 1}, offset = {0, 0, 0};
        switch (g.type) {
        case mjGEOM_SPHERE:
            mesh = &sv->sphere;
            scale = simd_make_float3(g.size[0], g.size[0], g.size[0]);
            break;
        case mjGEOM_ELLIPSOID:
            mesh = &sv->sphere;
            scale = simd_make_float3(g.size[0], g.size[1], g.size[2]);
            break;
        case mjGEOM_CAPSULE: {
            float rad = g.size[0], hl = g.size[2];
            uint64_t key = ((uint64_t)(uint32_t)lrintf(rad * 1e5f) << 32) |
                           (uint32_t)lrintf(hl * 1e5f);
            auto it = sv->capsules.find(key);
            if (it == sv->capsules.end()) {
                const int rings = 16, sectors = 32;
                it = sv->capsules
                         .emplace(key, make_mesh(sv->device,
                                                 capsule_mesh(rad, hl, rings, sectors),
                                                 grid_indices(rings + 1, sectors)))
                         .first;
            }
            mesh = &it->second;
            break;
        }
        case mjGEOM_CYLINDER:
            mesh = &sv->cylinder;
            scale = simd_make_float3(g.size[0], g.size[0], g.size[2]);
            break;
        case mjGEOM_BOX:
            mesh = &sv->box;
            scale = simd_make_float3(g.size[0], g.size[1], g.size[2]);
            break;
        case mjGEOM_PLANE:
            mesh = &sv->quad;
            scale = simd_make_float3(g.size[0] > 0 ? g.size[0] : big,
                                     g.size[1] > 0 ? g.size[1] : big, 1);
            break;
        case mjGEOM_MESH: {
            int mid = g.dataid >= 0 ? g.dataid / 2 : -1; // 2*id (+1: convex hull)
            if (mid >= 0 && mid < m->nmesh && m->mesh_facenum[mid] > 0)
                mesh = model_mesh(sv, m, mid);
            break;
        }
        case mjGEOM_ARROW:
        case mjGEOM_ARROW1:
        case mjGEOM_ARROW2: // the shaft only: a cylinder along +z of length size[2]
            mesh = &sv->cylinder;
            scale = simd_make_float3(g.size[0], g.size[1], 0.5f * g.size[2]);
            offset = simd_make_float3(0, 0, 0.5f * g.size[2]);
            break;
        default: // lines, labels, flexes, skins, height fields: not drawn
            break;
        }
        if (!mesh)
            continue;
        if (scale.x == 0 || scale.y == 0 || scale.z == 0)
            continue;
        geom_matrices(g, scale, offset, u);
        draw_mesh(enc, *mesh, u, colour_pass);
    }
}

void scene_view_render(SceneView *sv, const mjModel *m, const mjvScene *scn,
                       const mjrContext *con, int width, int height) {
    (void)con;
    if (!sv || !m || !scn)
        return;
    if (sv->mesh_model != m) {
        forget_model(sv);
        sv->mesh_model = m;
        set_clear_colour(sv, m);
    }
    // Render at the display's pixel density (width x height are ImGui units).
    float dpi = ImGui::GetIO().DisplayFramebufferScale.x;
    if (dpi <= 0)
        dpi = 1;
    int pw = std::max(1, (int)lrintf(width * dpi)),
        ph = std::max(1, (int)lrintf(height * dpi));
    if (pw != sv->width || ph != sv->height)
        make_targets(sv, pw, ph);
    int want_shadow = std::clamp(m->vis.quality.shadowsize, 256, 8192);
    if (want_shadow != sv->shadow_size)
        make_shadow_map(sv, want_shadow);

    // the camera: the average of MuJoCo's two eyes, the frustum as mjr_render
    // sets it for this aspect
    const mjvGLCamera &c0 = scn->camera[0], &c1 = scn->camera[1];
    simd_float3 eye = {(c0.pos[0] + c1.pos[0]) * 0.5f,
                       (c0.pos[1] + c1.pos[1]) * 0.5f,
                       (c0.pos[2] + c1.pos[2]) * 0.5f};
    simd_float3 fwd = {c0.forward[0], c0.forward[1], c0.forward[2]};
    simd_float3 up = {c0.up[0], c0.up[1], c0.up[2]};
    float aspect = (float)width / (float)height;
    float halfw = 0.5f * aspect * (c0.frustum_top - c0.frustum_bottom);
    simd_float4x4 vp = simd_mul(
        frustum_matrix(c0.frustum_center - halfw, c0.frustum_center + halfw,
                       c0.frustum_bottom, c0.frustum_top, c0.frustum_near,
                       c0.frustum_far),
        view_matrix(eye, fwd, up));

    FrameU fu = {};
    fu.view_proj = vp;
    fu.eye = simd_make_float4(eye, 1);
    int nlight = std::min(scn->nlight, kMaxLights), shadow_light = -1;
    for (int i = 0; i < nlight; i++) {
        const mjvLight &L = scn->lights[i];
        LightU &lu = fu.lights[i];
        lu.pos = simd_make_float4(L.pos[0], L.pos[1], L.pos[2],
                                  L.directional ? 1.f : 0.f);
        lu.dir = simd_make_float4(L.dir[0], L.dir[1], L.dir[2], 0);
        lu.ambient = simd_make_float4(L.ambient[0], L.ambient[1], L.ambient[2], 0);
        lu.diffuse = simd_make_float4(L.diffuse[0], L.diffuse[1], L.diffuse[2], 0);
        lu.specular =
            simd_make_float4(L.specular[0], L.specular[1], L.specular[2], 0);
        lu.att = simd_make_float4(L.attenuation[0], L.attenuation[1],
                                  L.attenuation[2], 0);
        bool cone = !L.directional && L.cutoff < 179.0f;
        lu.spot = simd_make_float4(cosf(L.cutoff * (float)M_PI / 180.0f),
                                   L.exponent, cone ? 1.f : 0.f, 0);
        if (shadow_light < 0 && L.castshadow && !L.headlight &&
            (L.directional || cone))
            shadow_light = i;
    }
    // the shadow-casting light's camera: orthographic over the model's extent
    // for a directional light, its cone for a spot light
    if (shadow_light >= 0) {
        const mjvLight &L = scn->lights[shadow_light];
        simd_float3 dir = simd_normalize(simd_make_float3(L.dir[0], L.dir[1], L.dir[2]));
        simd_float3 centre = {(float)m->stat.center[0], (float)m->stat.center[1],
                              (float)m->stat.center[2]};
        float R = (float)std::max(m->stat.extent, 0.1);
        if (L.directional) {
            simd_float4x4 lview = view_matrix(centre - dir * (2 * R), dir, up_for(dir));
            fu.light_vp = simd_mul(ortho_matrix(R, 0.01f * R, 4 * R), lview);
        } else {
            simd_float3 pos = {L.pos[0], L.pos[1], L.pos[2]};
            float half = std::min(L.cutoff, 80.0f) * (float)M_PI / 180.0f;
            float n = 0.01f * R, f = simd_distance(pos, centre) + 2 * R;
            float t = n * tanf(half);
            fu.light_vp = simd_mul(frustum_matrix(-t, t, -t, t, n, f),
                                   view_matrix(pos, dir, up_for(dir)));
        }
    }
    fu.counts = simd_make_int4(nlight, shadow_light, sv->shadow_size, 0);

    @autoreleasepool {
        id<MTLCommandBuffer> cmd = [sv->queue commandBuffer];
        {   // the shadow map (cleared only when no light casts shadows)
            MTLRenderPassDescriptor *sp = [MTLRenderPassDescriptor renderPassDescriptor];
            sp.depthAttachment.texture = sv->shadow_map;
            sp.depthAttachment.loadAction = MTLLoadActionClear;
            sp.depthAttachment.storeAction = MTLStoreActionStore;
            sp.depthAttachment.clearDepth = 1.0;
            id<MTLRenderCommandEncoder> enc = [cmd renderCommandEncoderWithDescriptor:sp];
            if (shadow_light >= 0) {
                [enc setRenderPipelineState:sv->shadow_pipeline];
                [enc setDepthStencilState:sv->depth_write];
                [enc setCullMode:MTLCullModeNone];
                [enc setDepthBias:0.0005f slopeScale:2.0f clamp:0.01f];
                [enc setVertexBytes:&fu length:sizeof fu atIndex:2];
                draw_geoms(sv, m, scn, enc, false, false);
            }
            [enc endEncoding];
        }
        {   // the image: opaque geoms, then transparent ones without depth
            // writes; MSAA resolved into the texture ImGui shows
            MTLRenderPassDescriptor *rp = [MTLRenderPassDescriptor renderPassDescriptor];
            rp.colorAttachments[0].texture = sv->msaa_color;
            rp.colorAttachments[0].resolveTexture = sv->color;
            rp.colorAttachments[0].loadAction = MTLLoadActionClear;
            rp.colorAttachments[0].storeAction = MTLStoreActionMultisampleResolve;
            rp.colorAttachments[0].clearColor =
                MTLClearColorMake(sv->clear.x, sv->clear.y, sv->clear.z, 1.0);
            rp.depthAttachment.texture = sv->msaa_depth;
            rp.depthAttachment.loadAction = MTLLoadActionClear;
            rp.depthAttachment.storeAction = MTLStoreActionDontCare;
            rp.depthAttachment.clearDepth = 1.0;
            id<MTLRenderCommandEncoder> enc = [cmd renderCommandEncoderWithDescriptor:rp];
            [enc setRenderPipelineState:sv->pipeline];
            [enc setCullMode:MTLCullModeNone];
            [enc setFrontFacingWinding:MTLWindingCounterClockwise];
            [enc setVertexBytes:&fu length:sizeof fu atIndex:2];
            [enc setFragmentBytes:&fu length:sizeof fu atIndex:2];
            [enc setFragmentTexture:sv->shadow_map atIndex:0];
            [enc setDepthStencilState:sv->depth_write];
            draw_geoms(sv, m, scn, enc, true, false);
            [enc setDepthStencilState:sv->depth_read];
            draw_geoms(sv, m, scn, enc, true, true);
            [enc endEncoding];
        }
        // Committed before the frame's ImGui command buffer on the same queue,
        // so the image is finished before ImGui samples it.
        [cmd commit];
    }
}
