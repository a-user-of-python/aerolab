#include <metal_stdlib>
using namespace metal;

struct MeshUniforms {
    float4x4 mvp;
    float4x4 model;
    float4 lightDir;      // xyz = direction TO the light
    float4 overrideColor; // w > 0.5: use rgb as a solid colour (wireframe)
};

// packed_float3: matches the tightly packed 9-float Swift vertex buffer.
struct MeshVertexIn {
    packed_float3 position;
    packed_float3 normal;
    packed_float3 color;
};

struct MeshVertexOut {
    float4 position [[position]];
    float3 normal;
    float3 color;
};

vertex MeshVertexOut mesh_vertex(const device MeshVertexIn *vertices [[buffer(0)]],
                                 constant MeshUniforms &u [[buffer(1)]],
                                 uint vid [[vertex_id]]) {
    MeshVertexIn in = vertices[vid];
    MeshVertexOut out;
    out.position = u.mvp * float4(float3(in.position), 1.0);
    out.normal = normalize((u.model * float4(float3(in.normal), 0.0)).xyz);
    out.color = float3(in.color);
    return out;
}

fragment float4 mesh_fragment(MeshVertexOut in [[stage_in]],
                              constant MeshUniforms &u [[buffer(1)]]) {
    if (u.overrideColor.w > 0.5) {
        return float4(u.overrideColor.rgb, 1.0);
    }
    float3 n = normalize(in.normal);
    float3 l = normalize(u.lightDir.xyz);
    // Two-sided lighting: imported meshes are not always wound consistently.
    float diffuse = abs(dot(n, l));
    float ambient = 0.38;
    float shade = ambient + (1.0 - ambient) * diffuse;
    return float4(in.color * shade, 1.0);
}

struct LineUniforms {
    float4x4 mvp;
};

struct LineVertexIn {
    packed_float3 position;
    packed_float3 color;
};

struct LineVertexOut {
    float4 position [[position]];
    float3 color;
};

vertex LineVertexOut line_vertex(const device LineVertexIn *vertices [[buffer(0)]],
                                 constant LineUniforms &u [[buffer(1)]],
                                 uint vid [[vertex_id]]) {
    LineVertexIn in = vertices[vid];
    LineVertexOut out;
    out.position = u.mvp * float4(float3(in.position), 1.0);
    out.color = float3(in.color);
    return out;
}

fragment float4 line_fragment(LineVertexOut in [[stage_in]]) {
    return float4(in.color, 1.0);
}

// MARK: - Live CFD flow lines + slice plane (v1.4)
// Trail vertices are body-frame metres from the core particle system
// (aero_particles_trails): each particle's recent path as line
// segments, coloured on the CPU by speed through the same five-stop
// map as the model colouring, at full opacity (alpha from the core is
// a constant 1.0 — lines do not fade). Drawn as 1px .line primitives:
// lines only, no dots or balls at the ends. The slice texture is cut
// from the same snapshot field on the CPU (velocity magnitude per cell).

struct TrailVertexIn {
    packed_float3 position;
    packed_float4 color;   // rgb by speed, a = core trail alpha (1.0)
};

struct TrailVertexOut {
    float4 position [[position]];
    float4 color;
};

vertex TrailVertexOut trail_vertex(const device TrailVertexIn *vertices [[buffer(0)]],
                                   constant LineUniforms &u [[buffer(1)]],
                                   uint vid [[vertex_id]]) {
    TrailVertexIn in = vertices[vid];
    TrailVertexOut out;
    out.position = u.mvp * float4(float3(in.position), 1.0);
    out.color = float4(in.color);
    return out;
}

fragment float4 trail_fragment(TrailVertexOut in [[stage_in]]) {
    return in.color;
}

struct SliceUniforms {
    float4x4 mvp;
    float opacity;
    float3 pad;
};

struct SliceVertexIn {
    packed_float3 position;
    packed_float2 uv;
};

struct SliceVertexOut {
    float4 position [[position]];
    float2 uv;
};

vertex SliceVertexOut slice_vertex(const device SliceVertexIn *vertices [[buffer(0)]],
                                   constant SliceUniforms &u [[buffer(1)]],
                                   uint vid [[vertex_id]]) {
    SliceVertexIn in = vertices[vid];
    SliceVertexOut out;
    out.position = u.mvp * float4(float3(in.position), 1.0);
    out.uv = float2(in.uv);
    return out;
}

fragment float4 slice_fragment(SliceVertexOut in [[stage_in]],
                               constant SliceUniforms &u [[buffer(1)]],
                               texture2d<float> tex [[texture(0)]]) {
    constexpr sampler s(filter::linear, address::clamp_to_edge);
    float4 c = tex.sample(s, in.uv);
    return float4(c.rgb, u.opacity);
}
