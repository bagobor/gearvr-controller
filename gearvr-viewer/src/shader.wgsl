// One shader for everything: coloured triangles, shaded by a fixed light unless they glow.

struct Globals {
    view_projection: mat4x4<f32>,
    // Direction toward the light, in the world.
    light: vec4<f32>,
};

@group(0) @binding(0) var<uniform> globals: Globals;

struct VertexIn {
    @location(0) position: vec3<f32>,
    @location(1) normal: vec3<f32>,
    @location(2) color: vec4<f32>,
    @location(3) glow: f32,
};

struct VertexOut {
    @builtin(position) clip: vec4<f32>,
    @location(0) color: vec4<f32>,
};

@vertex
fn vertex(in: VertexIn) -> VertexOut {
    // Light from the sky above and a little bounced back from below, plus one direct light.
    let sky = mix(0.16, 0.5, in.normal.z * 0.5 + 0.5);
    let direct = 0.75 * max(dot(in.normal, globals.light.xyz), 0.0);
    let shade = mix(sky + direct, 1.0, in.glow);

    var out: VertexOut;
    out.clip = globals.view_projection * vec4<f32>(in.position, 1.0);
    out.color = vec4<f32>(in.color.rgb * shade, in.color.a);
    return out;
}

@fragment
fn fragment(in: VertexOut) -> @location(0) vec4<f32> {
    return in.color;
}
