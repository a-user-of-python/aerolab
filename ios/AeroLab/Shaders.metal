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
