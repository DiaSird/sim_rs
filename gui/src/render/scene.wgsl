struct Scene {
    view_proj: mat4x4<f32>,
    light: vec4<f32>,
    eye: vec4<f32>,
    // Clipped geometry is hidden where dot(xyz, position) > w.
    clip: vec4<f32>,
    belly: vec4<f32>,
    stripe: vec4<f32>,
    // Length, nose length, half height, half width.
    body: vec4<f32>,
    // First window, last window, pitch, center height.
    windows: vec4<f32>,
    // Window width, window height, floor height, door height.
    openings: vec4<f32>,
    // Front door, rear door, door width.
    doors: vec4<f32>,
}

@group(0) @binding(0) var<uniform> scene: Scene;

const UNLIT: u32 = 1u;
const FUSELAGE: u32 = 2u;
const CLIPPED: u32 = 16u;

struct Varying {
    @builtin(position) clip: vec4<f32>,
    @location(0) normal: vec3<f32>,
    @location(1) color: vec4<f32>,
    @location(2) position: vec3<f32>,
    @location(3) @interpolate(flat) style: u32,
}

@vertex
fn vertex(
    @location(0) position: vec3<f32>,
    @location(1) normal: vec3<f32>,
    @location(2) style: u32,
    @location(3) color: vec4<f32>,
) -> Varying {
    return Varying(scene.view_proj * vec4(position, 1.0), normal, color, position, style);
}

// Lines lie on surfaces. They are moved a little towards the eye, or half of them would vanish.
@vertex
fn line_vertex(
    @location(0) position: vec3<f32>,
    @location(1) normal: vec3<f32>,
    @location(2) style: u32,
    @location(3) color: vec4<f32>,
) -> Varying {
    let near = mix(position, scene.eye.xyz, 0.002);
    return Varying(scene.view_proj * vec4(near, 1.0), normal, color, position, style);
}

// 1 inside a shape whose signed distance `d` is negative, with a soft edge one pixel wide.
fn inside(d: f32, pixel: f32) -> f32 {
    return 1.0 - smoothstep(-pixel, pixel, d);
}

fn rounded_box(p: vec2<f32>, half: vec2<f32>, radius: f32) -> f32 {
    let q = abs(p) - half + radius;
    return length(max(q, vec2(0.0))) + min(max(q.x, q.y), 0.0) - radius;
}

fn fuselage_paint(base: vec3<f32>, p: vec3<f32>) -> vec3<f32> {
    let pixel = 0.7 * max(length(dpdx(p)), length(dpdy(p)));
    let length_ = scene.body.x;
    let half = scene.body.z;
    var color = base;
    color = mix(color, scene.belly.rgb, inside(p.z + 0.5 * half, pixel));

    // A stripe below the windows that sweeps up into the tail.
    let aft = max(p.x / length_ - 0.68, 0.0);
    let middle = scene.windows.w - 1.15 * scene.openings.y + 26.0 * aft * aft * half;
    let width = 0.055 * half + 1.6 * aft * half;
    let band = max(abs(p.z - middle) - width, scene.body.y * 0.55 - p.x);
    color = mix(color, scene.stripe.rgb, inside(band, pixel));

    let glass = vec3(0.05, 0.08, 0.13);
    let side = step(0.3 * scene.body.w, abs(p.y));
    // Cabin windows.
    let row = round((p.x - scene.windows.x) / scene.windows.z);
    let last = floor((scene.windows.y - scene.windows.x) / scene.windows.z);
    let center = scene.windows.x + clamp(row, 0.0, last) * scene.windows.z;
    let window = rounded_box(vec2(p.x - center, p.z - scene.windows.w), 0.5 * scene.openings.xy, 0.45 * scene.openings.x);
    color = mix(color, vec3(0.62, 0.65, 0.69), side * inside(window - 0.03, pixel));
    color = mix(color, glass, side * inside(window, pixel));

    // Door outlines.
    let door_x = select(scene.doors.y, scene.doors.x, p.x < 0.5 * length_);
    let door_z = scene.openings.z + 0.5 * scene.openings.w;
    let door = rounded_box(vec2(p.x - door_x, p.z - door_z), 0.5 * vec2(scene.doors.z, scene.openings.w), 0.15);
    color = mix(color, vec3(0.35, 0.38, 0.42), side * inside(abs(door) - 0.02, pixel));
    let porthole = length(vec2(p.x - door_x, p.z - scene.windows.w)) - 0.1;
    color = mix(color, glass, side * inside(porthole, pixel));

    // Cockpit windows, split by posts.
    let nose = scene.body.y;
    let low = 0.24 * half;
    let high = min(0.30 * half + 1.6 * (p.x - 0.18 * nose), 0.52 * half);
    var cockpit = max(max(low - p.z, p.z - high), max(0.14 * nose - p.x, p.x - 0.46 * nose));
    let post = min(abs(abs(p.y) - 0.02), min(abs(p.x - 0.27 * nose), abs(p.x - 0.37 * nose)));
    cockpit = max(cockpit, 0.035 - post);
    color = mix(color, glass, inside(cockpit, pixel));
    return color;
}

@fragment
fn fragment(in: Varying) -> @location(0) vec4<f32> {
    let kind = in.style & 15u;
    var color = in.color.rgb;
    if kind == FUSELAGE {
        color = fuselage_paint(color, in.position);
    }
    if (in.style & CLIPPED) != 0u && dot(scene.clip.xyz, in.position) > scene.clip.w {
        discard;
    }
    if kind == UNLIT {
        return vec4(color, in.color.a);
    }
    let view = normalize(scene.eye.xyz - in.position);
    var normal = normalize(in.normal);
    // Cut shells show their inside.
    if dot(normal, view) < 0.0 {
        normal = -normal;
    }
    let sky = 0.5 + 0.5 * normal.z;
    let sun = max(dot(normal, scene.light.xyz), 0.0);
    let lit = 0.34 + 0.22 * sky + 0.52 * sun;
    let shine = pow(max(dot(normal, normalize(scene.light.xyz + view)), 0.0), 48.0);
    // Glossy paint; `light.w` turns the gloss off for color scales.
    return vec4(color * lit + 0.28 * scene.light.w * shine, in.color.a);
}
