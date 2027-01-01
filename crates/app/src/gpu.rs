//! Draws the machine with the graphics card. Everything unsafe of this program is in this file and in
//! `shot.rs`: the calls of OpenGL. The picture is made away from the screen and shown in the window as an image.

#![allow(unsafe_code)]

use crate::mesh::Mesh;
use eframe::egui::TextureId;
use eframe::glow::{self, HasContext};
use glam::{Mat4, Vec3, Vec4, vec3, vec4};
use std::sync::Arc;

/// One thing in the picture: place, colour and material.
#[derive(Clone, Copy, Debug)]
#[repr(C)]
pub struct Inst {
    /// Rows of the matrix
    pub m: [[f32; 4]; 3],
    /// Colour and own light
    pub color: [f32; 4],
    /// Roughness, metal, which cut, pattern
    pub mat: [f32; 4],
}

/// A corner of something that glows and lets light through.
#[derive(Clone, Copy, Debug)]
#[repr(C)]
pub struct Glow {
    pub p: [f32; 3],
    pub c: [f32; 3],
}

#[derive(Clone, Copy, Debug)]
pub struct Eye {
    pub at: Vec3,
    pub to: Vec3,
    /// Opening from top to bottom in radians
    pub open: f32,
}

impl Eye {
    pub fn matrix(&self, aspect: f32) -> Mat4 {
        glam::camera::rh::proj::opengl::perspective(self.open, aspect, 0.02, 30.0) * glam::camera::rh::view::look_at_mat4(self.at, self.to, Vec3::Z)
    }

    /// Direction through a point of the picture.
    pub fn ray(&self, aspect: f32, at: [f32; 2]) -> Vec3 {
        let f = (self.to - self.at).normalize();
        let r = f.cross(Vec3::Z).normalize();
        let u = r.cross(f);
        let t = (0.5 * self.open).tan();
        (f + r * ((2.0 * at[0] - 1.0) * t * aspect) + u * ((1.0 - 2.0 * at[1]) * t)).normalize()
    }
}

#[derive(Clone, Debug, Default)]
pub struct Scene {
    /// For every mesh what is drawn with it
    pub insts: Vec<Vec<Inst>>,
    pub glow: Vec<Glow>,
    /// Parts with this cut disappear on the positive side of the plane
    pub cuts: [Vec4; 4],
    /// From 0 (lab) to 1 (night): how much of the room light is off
    pub night: f32,
}

pub trait Register {
    fn register(&mut self, t: glow::Texture) -> TextureId;
}

const COMMON: &str = "#version 330 core
precision highp float;
";

const VERT: &str = "
layout(location=0) in vec3 p; layout(location=1) in vec3 n;
layout(location=2) in vec4 r0; layout(location=3) in vec4 r1; layout(location=4) in vec4 r2;
layout(location=5) in vec4 ic; layout(location=6) in vec4 im;
uniform mat4 vp;
out vec3 wp; out vec3 wn; out vec3 lp; flat out vec4 c; flat out vec4 m;
void main() {
    vec4 q = vec4(p, 1.0);
    wp = vec3(dot(r0, q), dot(r1, q), dot(r2, q));
    vec3 a = vec3(r0.x, r1.x, r2.x), b = vec3(r0.y, r1.y, r2.y), d = vec3(r0.z, r1.z, r2.z);
    // Also right for parts that are longer in one direction
    wn = a * n.x / dot(a, a) + b * n.y / dot(b, b) + d * n.z / dot(d, d);
    lp = p; c = ic; m = im;
    gl_Position = vp * vec4(wp, 1.0);
}";

const CUT: &str = "
in vec3 wp; in vec3 wn; in vec3 lp; flat in vec4 c; flat in vec4 m;
uniform vec4 cuts[4]; uniform float above;
void cut() {
    int k = int(m.z + 0.5);
    if (k > 0 && dot(cuts[k - 1], vec4(wp, 1.0)) > 0.0) discard;
    if (wp.z < above) discard;
}";

const SHADOW: &str = "void main() { cut(); }";

const FRAG: &str = "
uniform vec3 eye; uniform mat4 sun; uniform sampler2DShadow shade; uniform sampler2D mirror; uniform vec2 size; uniform float flip; uniform float night;
out vec4 o;
const float PI = 3.14159265;
const vec3 L = normalize(vec3(-0.55, 0.62, 1.05));
float box(vec3 d, vec3 n, vec3 x, vec2 h, float s) {
    float k = dot(d, n);
    if (k <= 0.02) return 0.0;
    vec3 y = cross(n, x);
    vec2 q = vec2(dot(d, x), dot(d, y)) / k;
    vec2 e = smoothstep(h + s, h - s * 0.6, abs(q));
    return e.x * e.y;
}
// A photo studio: soft boxes in a dark room. Rough things see it blurred.
vec3 room(vec3 d, float r) {
    float s = 0.03 + r * r * 1.7;
    float weak = 1.0 / (1.0 + 5.0 * r * r);
    vec3 col = mix(vec3(0.050, 0.055, 0.062), vec3(0.19, 0.20, 0.215), smoothstep(-0.5, 1.0, d.z));
    col = mix(col, vec3(0.10, 0.092, 0.085), smoothstep(0.15, -0.6, d.z) * 0.7);
    vec3 up = normalize(vec3(0.05, 0.25, 1.0));
    col += vec3(1.0, 0.97, 0.92) * 4.6 * weak * box(d, up, normalize(cross(vec3(0, 1, 0), up)), vec2(0.75, 0.28), s);
    vec3 le = normalize(vec3(-1.0, 0.45, 0.38));
    col += vec3(0.80, 0.90, 1.0) * 3.3 * weak * box(d, le, normalize(cross(vec3(0, 0, 1), le)), vec2(0.22, 0.65), s);
    vec3 ri = normalize(vec3(1.0, -0.15, 0.45));
    col += vec3(1.0, 0.80, 0.60) * 2.6 * weak * box(d, ri, normalize(cross(vec3(0, 0, 1), ri)), vec2(0.30, 0.55), s);
    vec3 ba = normalize(vec3(0.15, -1.0, 0.55));
    col += vec3(0.75, 0.86, 1.0) * 2.2 * weak * box(d, ba, normalize(cross(vec3(0, 0, 1), ba)), vec2(0.9, 0.12), s);
    return col * mix(1.0, 0.22, night);
}
float lit(vec3 p, vec3 n) {
    vec4 q = sun * vec4(p + n * 0.0035, 1.0);
    vec3 s = q.xyz * 0.5 + 0.5;
    if (any(lessThan(s, vec3(0.0))) || any(greaterThan(s, vec3(1.0)))) return 1.0;
    float a = fract(52.9829189 * fract(dot(gl_FragCoord.xy, vec2(0.06711056, 0.00583715)))) * 6.2831853;
    float sum = 0.0;
    for (int i = 0; i < 14; i++) {
        float r = sqrt((float(i) + 0.5) / 14.0) * 2.6 / 2048.0, t = a + float(i) * 2.3999632;
        sum += texture(shade, vec3(s.xy + r * vec2(cos(t), sin(t)), s.z - 0.0009));
    }
    return sum / 14.0;
}
vec3 light(vec3 n, vec3 v, vec3 l, vec3 col, vec3 f0, vec3 dif, float r) {
    float nl = dot(n, l);
    if (nl <= 0.0) return vec3(0.0);
    vec3 h = normalize(v + l);
    float a = max(r * r, 0.004), nh = max(dot(n, h), 0.0), nv = max(dot(n, v), 1e-3), a2 = a * a;
    float d = a2 / (PI * pow(nh * nh * (a2 - 1.0) + 1.0, 2.0));
    float g = 0.5 / mix(2.0 * nl * nv, nl + nv, a);
    vec3 f = f0 + (1.0 - f0) * pow(1.0 - max(dot(v, h), 0.0), 5.0);
    return (dif / PI * (1.0 - f) + min(d * g, 40.0) * f) * col * nl;
}
float hash(vec2 p) { return fract(sin(dot(p, vec2(127.1, 311.7))) * 43758.5453); }
float noise(vec2 p) { vec2 i = floor(p), f = fract(p); f = f * f * (3.0 - 2.0 * f);
    return mix(mix(hash(i), hash(i + vec2(1, 0)), f.x), mix(hash(i + vec2(0, 1)), hash(i + vec2(1, 1)), f.x), f.y); }
float line(float d, float w) { float e = fwidth(d); return smoothstep(w + e, w - e, abs(d)); }
BACKDROP
void main() {
    cut();
    vec3 v = normalize(eye - wp), n = normalize(wn);
    bool front = (gl_FrontFacing ? 1.0 : -1.0) * flip > 0.0;
    vec3 col = c.rgb; float rough = m.x, metal = m.y; int pat = int(m.w + 0.5);
    if (!front) {
        if (m.z > 0.5) {
            // The inside of a part that is cut: shown as a flat cut face, with the lines of a drawing
            float h = smoothstep(0.35, 0.65, abs(fract((gl_FragCoord.x + gl_FragCoord.y) / 9.0) - 0.5) * 2.0);
            o = vec4(mix(col * 0.55 + 0.05, col * 0.9 + 0.16, h) * mix(1.0, 0.45, night), 1.0);
            return;
        }
        n = -n;
    }
    float mir = 0.0;
    if (pat == 1) { // the ball: twelve dark patches
        float f = 1.618034, best = 0.0; vec3 d = normalize(lp);
        for (int i = 0; i < 4; i++) { float s = i < 2 ? 1.0 : -1.0, t = (i & 1) == 0 ? 1.0 : -1.0;
            best = max(best, max(dot(d, normalize(vec3(0.0, s, t * f))), max(dot(d, normalize(vec3(s, t * f, 0.0))), dot(d, normalize(vec3(t * f, 0.0, s)))))); }
        float e = fwidth(best);
        col = mix(col, vec3(0.035, 0.04, 0.045), smoothstep(0.935 - e, 0.935 + e, best));
        n = normalize(n + 0.05 * (vec3(noise(lp.xy * 900.0), noise(lp.yz * 900.0), noise(lp.zx * 900.0)) - 0.5));
    } else if (pat == 2) { // carbon fibre
        vec2 q = vec2(atan(lp.y, lp.x) * 5.0, lp.z * 260.0);
        float w = mod(floor(q.x) + floor(q.y), 2.0);
        col *= mix(0.6, 1.5, w); rough = mix(0.22, 0.42, w);
    } else if (pat == 3) { // brushed or milled metal
        rough = clamp(rough + 0.10 * (noise(vec2(lp.x + lp.y, lp.z) * vec2(2200.0, 90.0)) - 0.5), 0.05, 1.0);
    } else if (pat == 4) { // the floor
        vec2 q = wp.xy;
        float fine = noise(q * 420.0), big = noise(q * 2.3) + 0.5 * noise(q * 9.0);
        col *= 0.86 + 0.16 * fine + 0.10 * big;
        rough = 0.30 + 0.08 * big;
        float paint = 0.0;
        paint = max(paint, line(q.y - 2.0, 0.0125) * step(abs(q.x), 0.62));
        paint = max(paint, line(q.y, 0.0125) * step(abs(q.x), 0.54));
        vec2 b = abs(q - vec2(0.0, 0.25)) - vec2(0.72, 0.45);
        paint = max(paint, line(max(b.x, b.y), 0.009) * step(0.0, q.y));
        for (int i = 0; i < 4; i++) { vec2 z = q - vec2(i < 2 ? -0.5 : 0.5, (i & 1) == 0 ? 0.7 : 1.4);
            paint = max(paint, max(line(z.x, 0.004) * step(abs(z.y), 0.035), line(z.y, 0.004) * step(abs(z.x), 0.035))); }
        for (int i = 1; i < 20; i++) { float y = 0.1 * float(i); paint = max(paint, line(q.y - y, 0.0018) * step(abs(q.x + 0.80), (i % 5) == 0 ? 0.05 : 0.025)); }
        col = mix(col, vec3(0.80, 0.80, 0.77) * (0.9 + 0.1 * fine), paint * 0.92);
        rough = mix(rough, 0.55, paint);
        mir = 1.0;
    } else if (pat == 5) { // solder resist with copper lanes
        vec2 g = lp.xy * 520.0; float l = 0.0;
        for (int i = 0; i < 2; i++) { vec2 k = i == 0 ? g : g.yx * 1.13 + 7.0; float row = floor(k.y); float on = step(0.45, noise(vec2(floor(k.x * 0.16 + hash(vec2(row, 3.0)) * 9.0), row * 7.7)));
            l = max(l, on * smoothstep(0.34, 0.24, abs(fract(k.y) - 0.5))); }
        col = mix(col, col * 1.9 + vec3(0.02, 0.03, 0.0), l);
    } else if (pat == 6) { // foam: fine pores
        float k = noise(wp.xz * 900.0) * noise(wp.xz * 1700.0 + 3.0);
        col *= 0.90 + 0.22 * k; n = normalize(n + 0.10 * (vec3(noise(wp.xz * 1300.0), 0.5, noise(wp.zx * 1300.0 + 5.0)) - 0.5));
    } else if (pat == 8) { // carbon fibre on a flat plate
        vec2 q = lp.xy * 330.0; float w = mod(floor((q.x + q.y) * 0.5) + floor((q.x - q.y) * 0.5), 2.0);
        col *= mix(0.6, 1.5, w); rough = mix(0.20, 0.40, w);
    } else if (pat == 7) { // laminated steel, seen from the side
        float k = fract(lp.z * 2000.0); col *= 0.55 + 0.6 * smoothstep(0.0, 0.25, k);
    }
    vec3 f0 = mix(vec3(0.04), col, metal), dif = col * (1.0 - metal);
    float nv = max(dot(n, v), 0.0);
    vec3 r = reflect(-v, n);
    vec3 fr = f0 + (max(vec3(1.0 - rough), f0) - f0) * pow(1.0 - nv, 5.0);
    float sh = lit(wp, n);
    float on = mix(1.0, 0.10, night);
    vec3 sum = light(n, v, L, vec3(1.0, 0.95, 0.88) * 3.1 * on, f0, dif, rough) * sh;
    // The lamp on the mast, which the camera of the robot needs
    vec3 to = vec3(0.0, -0.33, 1.32) - wp; float dd = dot(to, to);
    sum += light(n, v, normalize(to), vec3(0.93, 0.97, 1.0) * mix(0.55, 1.9, night) / (0.25 + dd), f0, dif, rough) * smoothstep(-0.3, 0.6, dot(normalize(to), vec3(0.0, -0.55, 0.83)));
    vec3 env = room(r, rough);
    float under = mix(1.0, smoothstep(-0.02, 0.35, wp.z + 0.12), 0.45 * step(n.z, 0.3));
    sum += (dif * room(n, 1.0) * 1.15 + env * fr) * under;
    if (mir > 0.5) {
        vec2 uv = gl_FragCoord.xy / size;
        float lod = 1.0 + 3.0 * (rough - 0.30);
        vec3 refl = textureLod(mirror, uv, lod).rgb * 0.5 + textureLod(mirror, uv, lod + 1.4).rgb * 0.5;
        float f = 0.09 + 0.62 * pow(1.0 - nv, 3.5);
        sum = sum * (1.0 - 0.5 * f) + refl * f - env * fr * 0.6;
        // The room ends in the dark
        float far = smoothstep(1.5, 4.6, length(wp.xy - vec2(0.0, 0.7)));
        sum = mix(max(sum, 0.0), backdrop(uv), far);
    }
    sum += c.rgb * c.a;
    o = vec4(max(sum, 0.0), 1.0);
}";

const FULL: &str = "out vec2 uv; void main() { uv = vec2((gl_VertexID << 1) & 2, gl_VertexID & 2); gl_Position = vec4(uv * 2.0 - 1.0, 0.0, 1.0); }";

const BACK: &str = "in vec2 uv; out vec4 o; uniform float night;
BACKDROP
void main() { o = vec4(backdrop(uv), 1.0); }";

/// What is behind everything. The floor fades into it, so there is no horizon.
const BACKDROP: &str = "vec3 backdrop(vec2 u) {
    float d = length((u - vec2(0.5, 0.62)) * vec2(1.0, 0.8));
    return mix(vec3(0.050, 0.060, 0.068), vec3(0.010, 0.012, 0.015), smoothstep(0.0, 0.72, d)) * mix(1.0, 0.30, night);
}";

const GLOWV: &str =
    "layout(location=0) in vec3 p; layout(location=1) in vec3 c; uniform mat4 vp; out vec3 k; void main() { k = c; gl_Position = vp * vec4(p, 1.0); }";
const GLOWF: &str = "in vec3 k; out vec4 o; void main() { o = vec4(k, 1.0); }";

const AO: &str = "in vec2 uv; out vec4 o; uniform sampler2D depth; uniform vec2 near_far; uniform vec2 tang; uniform vec2 px;
float z(vec2 u) { float d = texture(depth, u).r * 2.0 - 1.0; return 2.0 * near_far.x * near_far.y / (near_far.y + near_far.x - d * (near_far.y - near_far.x)); }
vec3 at(vec2 u) { float k = z(u); return vec3((u * 2.0 - 1.0) * tang * k, -k); }
void main() {
    vec3 p = at(uv);
    if (-p.z > 25.0) { o = vec4(1.0); return; }
    vec3 r = at(uv + vec2(px.x, 0.0)) - p, l = p - at(uv - vec2(px.x, 0.0)), u = at(uv + vec2(0.0, px.y)) - p, d = p - at(uv - vec2(0.0, px.y));
    vec3 n = normalize(cross(abs(r.z) < abs(l.z) ? r : l, abs(u.z) < abs(d.z) ? u : d));
    float a = fract(52.9829189 * fract(dot(gl_FragCoord.xy, vec2(0.06711056, 0.00583715)))) * 6.2831853, sum = 0.0;
    for (int s = 0; s < 2; s++) {
        float R = s == 0 ? 0.035 : 0.16;
        for (int i = 0; i < 9; i++) {
            float t = a + float(i) * 2.3999632, k = sqrt((float(i) + 0.6) / 9.0) * R;
            vec2 q = uv + vec2(cos(t), sin(t)) * k / (tang * -p.z) * 0.5;
            vec3 w = at(q) - p; float len = length(w) + 1e-5;
            sum += max(dot(w / len, n) - 0.08, 0.0) * smoothstep(1.6 * R, 0.3 * R, len);
        }
    }
    o = vec4(pow(clamp(1.0 - sum / 9.0 * 1.35, 0.0, 1.0), 1.25));
}";

const SOFT: &str = "in vec2 uv; out vec4 o; uniform sampler2D a; uniform vec2 px; uniform float k;
void main() {
    vec3 s = vec3(0.0);
    s += texture(a, uv + px * vec2(-1.0, -1.0)).rgb + texture(a, uv + px * vec2(1.0, -1.0)).rgb + texture(a, uv + px * vec2(-1.0, 1.0)).rgb + texture(a, uv + px * vec2(1.0, 1.0)).rgb;
    s += 2.0 * (texture(a, uv + px * vec2(-1.0, 0.0)).rgb + texture(a, uv + px * vec2(1.0, 0.0)).rgb + texture(a, uv + px * vec2(0.0, -1.0)).rgb + texture(a, uv + px * vec2(0.0, 1.0)).rgb) + 4.0 * texture(a, uv).rgb;
    s /= 16.0;
    // Only what is brighter than white shines around itself
    if (k > 0.0) { s = min(s, vec3(24.0)); float l = max(s.r, max(s.g, s.b)); s *= max(l - k, 0.0) / max(l, 1e-4); }
    o = vec4(s, 1.0);
}";

const LAST: &str = "in vec2 uv; out vec4 o; uniform sampler2D pic; uniform sampler2D ao; uniform sampler2D b0; uniform sampler2D b1; uniform sampler2D b2; uniform sampler2D b3; uniform vec2 px;
vec3 film(vec3 x) { // Hable's curve keeps the colours of bright things better than a clip
    const float A = 0.22, B = 0.30, C = 0.10, D = 0.20, E = 0.01, F = 0.30;
    return ((x * (A * x + C * B) + D * E) / (x * (A * x + B) + D * F)) - E / F; }
void main() {
    float a = 0.0;
    for (int i = -1; i <= 1; i++) for (int j = -1; j <= 1; j++) a += texture(ao, uv + vec2(i, j) * px * 1.6).r;
    vec3 c = texture(pic, uv).rgb;
    float l = dot(c, vec3(0.3, 0.6, 0.1));
    c *= mix(a / 9.0, 1.0, smoothstep(1.2, 4.0, l));
    c += 0.20 * texture(b0, uv).rgb + 0.17 * texture(b1, uv).rgb + 0.14 * texture(b2, uv).rgb + 0.10 * texture(b3, uv).rgb;
    c = film(c * 2.05) / film(vec3(9.0));
    vec2 q = uv - 0.5; c *= 1.0 - 0.45 * dot(q, q);
    c = mix(c * 12.92, 1.055 * pow(max(c, 1e-6), vec3(1.0 / 2.4)) - 0.055, step(0.0031308, c));
    c += (fract(52.9829189 * fract(dot(gl_FragCoord.xy, vec2(0.06711056, 0.00583715)))) - 0.5) / 255.0;
    o = vec4(c, 1.0);
}";

struct Form {
    array: glow::VertexArray,
    count: i32,
    insts: glow::Buffer,
}

struct Target {
    fbo: glow::Framebuffer,
    tex: glow::Texture,
    size: [i32; 2],
}

/// Everything that depends on the size of the picture.
struct Room {
    size: [i32; 2],
    multi: glow::Framebuffer,
    buffers: [glow::Renderbuffer; 2],
    flat: Target,
    depth: glow::Texture,
    mirror: Target,
    mirror_depth: glow::Renderbuffer,
    ao: Target,
    bloom: Vec<Target>,
    out: Target,
    id: Option<TextureId>,
}

pub struct Gpu {
    gl: Arc<glow::Context>,
    forms: Vec<Form>,
    main: glow::Program,
    shadow: glow::Program,
    back: glow::Program,
    glow: glow::Program,
    ao: glow::Program,
    soft: glow::Program,
    last: glow::Program,
    empty: glow::VertexArray,
    glow_array: glow::VertexArray,
    glow_buffer: glow::Buffer,
    sun: Target,
    room: Option<Room>,
    /// Points of the picture for one point of the window
    pub finer: f32,
    pub card: String,
}

unsafe fn program(gl: &glow::Context, v: &str, f: &str) -> Result<glow::Program, String> {
    unsafe {
        let p = gl.create_program()?;
        for (kind, text) in [(glow::VERTEX_SHADER, v), (glow::FRAGMENT_SHADER, f)] {
            let s = gl.create_shader(kind)?;
            gl.shader_source(s, &format!("{COMMON}{text}"));
            gl.compile_shader(s);
            if !gl.get_shader_compile_status(s) {
                return Err(gl.get_shader_info_log(s));
            }
            gl.attach_shader(p, s);
            gl.delete_shader(s);
        }
        gl.link_program(p);
        if gl.get_program_link_status(p) { Ok(p) } else { Err(gl.get_program_info_log(p)) }
    }
}

unsafe fn texture(gl: &glow::Context, size: [i32; 2], inner: u32, format: u32, kind: u32, mips: bool) -> Result<glow::Texture, String> {
    unsafe {
        let t = gl.create_texture()?;
        gl.bind_texture(glow::TEXTURE_2D, Some(t));
        gl.tex_image_2d(glow::TEXTURE_2D, 0, inner as i32, size[0], size[1], 0, format, kind, glow::PixelUnpackData::Slice(None));
        let min = if mips { glow::LINEAR_MIPMAP_LINEAR } else { glow::LINEAR };
        gl.tex_parameter_i32(glow::TEXTURE_2D, glow::TEXTURE_MIN_FILTER, min as i32);
        gl.tex_parameter_i32(glow::TEXTURE_2D, glow::TEXTURE_MAG_FILTER, glow::LINEAR as i32);
        gl.tex_parameter_i32(glow::TEXTURE_2D, glow::TEXTURE_WRAP_S, glow::CLAMP_TO_EDGE as i32);
        gl.tex_parameter_i32(glow::TEXTURE_2D, glow::TEXTURE_WRAP_T, glow::CLAMP_TO_EDGE as i32);
        Ok(t)
    }
}

unsafe fn target(gl: &glow::Context, size: [i32; 2], inner: u32, format: u32, kind: u32, mips: bool) -> Result<Target, String> {
    unsafe {
        let tex = texture(gl, size, inner, format, kind, mips)?;
        let fbo = gl.create_framebuffer()?;
        gl.bind_framebuffer(glow::FRAMEBUFFER, Some(fbo));
        gl.framebuffer_texture_2d(glow::FRAMEBUFFER, glow::COLOR_ATTACHMENT0, glow::TEXTURE_2D, Some(tex), 0);
        Ok(Target { fbo, tex, size })
    }
}

fn bytes<T>(v: &[T]) -> &[u8] {
    // SAFETY: only used for the plain number types above, which have no gaps.
    unsafe { std::slice::from_raw_parts(v.as_ptr().cast(), std::mem::size_of_val(v)) }
}

const SUN: i32 = 2048;

impl Gpu {
    pub fn new(gl: Arc<glow::Context>, meshes: &[Mesh]) -> Result<Self, String> {
        // SAFETY: the context is current while the program draws, and every object is made here and used here.
        unsafe {
            let mut forms = Vec::new();
            for m in meshes {
                let array = gl.create_vertex_array()?;
                gl.bind_vertex_array(Some(array));
                let b = gl.create_buffer()?;
                gl.bind_buffer(glow::ARRAY_BUFFER, Some(b));
                gl.buffer_data_u8_slice(glow::ARRAY_BUFFER, bytes(&m.verts), glow::STATIC_DRAW);
                for (i, at) in [(0, 0), (1, 12)] {
                    gl.enable_vertex_attrib_array(i);
                    gl.vertex_attrib_pointer_f32(i, 3, glow::FLOAT, false, 24, at);
                }
                let e = gl.create_buffer()?;
                gl.bind_buffer(glow::ELEMENT_ARRAY_BUFFER, Some(e));
                gl.buffer_data_u8_slice(glow::ELEMENT_ARRAY_BUFFER, bytes(&m.index), glow::STATIC_DRAW);
                let insts = gl.create_buffer()?;
                gl.bind_buffer(glow::ARRAY_BUFFER, Some(insts));
                for i in 0..5 {
                    gl.enable_vertex_attrib_array(2 + i);
                    gl.vertex_attrib_pointer_f32(2 + i, 4, glow::FLOAT, false, 80, 16 * i as i32);
                    gl.vertex_attrib_divisor(2 + i, 1);
                }
                forms.push(Form { array, count: m.index.len() as i32, insts });
            }
            let glow_array = gl.create_vertex_array()?;
            gl.bind_vertex_array(Some(glow_array));
            let glow_buffer = gl.create_buffer()?;
            gl.bind_buffer(glow::ARRAY_BUFFER, Some(glow_buffer));
            for (i, at) in [(0, 0), (1, 12)] {
                gl.enable_vertex_attrib_array(i);
                gl.vertex_attrib_pointer_f32(i, 3, glow::FLOAT, false, 24, at);
            }
            let empty = gl.create_vertex_array()?;
            gl.bind_vertex_array(None);

            let tex = texture(&gl, [SUN; 2], glow::DEPTH_COMPONENT24, glow::DEPTH_COMPONENT, glow::UNSIGNED_INT, false)?;
            gl.tex_parameter_i32(glow::TEXTURE_2D, glow::TEXTURE_COMPARE_MODE, glow::COMPARE_REF_TO_TEXTURE as i32);
            let fbo = gl.create_framebuffer()?;
            gl.bind_framebuffer(glow::FRAMEBUFFER, Some(fbo));
            gl.framebuffer_texture_2d(glow::FRAMEBUFFER, glow::DEPTH_ATTACHMENT, glow::TEXTURE_2D, Some(tex), 0);
            gl.draw_buffers(&[glow::NONE]);
            let sun = Target { fbo, tex, size: [SUN; 2] };
            let card = gl.get_parameter_string(glow::RENDERER);
            Ok(Self {
                main: program(&gl, VERT, &format!("{CUT}{}", FRAG.replace("BACKDROP", BACKDROP)))?,
                shadow: program(&gl, VERT, &format!("{CUT}{SHADOW}"))?,
                back: program(&gl, FULL, &BACK.replace("BACKDROP", BACKDROP))?,
                glow: program(&gl, GLOWV, GLOWF)?,
                ao: program(&gl, FULL, AO)?,
                soft: program(&gl, FULL, SOFT)?,
                last: program(&gl, FULL, LAST)?,
                forms,
                empty,
                glow_array,
                glow_buffer,
                sun,
                room: None,
                finer: 1.0,
                card,
                gl,
            })
        }
    }

    unsafe fn make_room(&mut self, size: [i32; 2], keep: Option<TextureId>) -> Result<(), String> {
        let gl = &self.gl;
        unsafe {
            if let Some(r) = self.room.take() {
                for t in [&r.flat, &r.mirror, &r.ao, &r.out].into_iter().chain(&r.bloom) {
                    gl.delete_framebuffer(t.fbo);
                    // The window may still hold the last picture for this frame, so that one stays until its number is used again.
                    gl.delete_texture(t.tex);
                }
                gl.delete_framebuffer(r.multi);
                r.buffers.iter().chain([&r.mirror_depth]).for_each(|b| gl.delete_renderbuffer(*b));
                gl.delete_texture(r.depth);
            }
            let hdr = |s: [i32; 2], mips| target(gl, s, glow::RGBA16F, glow::RGBA, glow::HALF_FLOAT, mips);
            let multi = gl.create_framebuffer()?;
            gl.bind_framebuffer(glow::FRAMEBUFFER, Some(multi));
            let make = |inner, at| -> Result<_, String> {
                let b = gl.create_renderbuffer()?;
                gl.bind_renderbuffer(glow::RENDERBUFFER, Some(b));
                gl.renderbuffer_storage_multisample(glow::RENDERBUFFER, 4, inner, size[0], size[1]);
                gl.framebuffer_renderbuffer(glow::FRAMEBUFFER, at, glow::RENDERBUFFER, Some(b));
                Ok(b)
            };
            let buffers = [make(glow::RGBA16F, glow::COLOR_ATTACHMENT0)?, make(glow::DEPTH_COMPONENT24, glow::DEPTH_ATTACHMENT)?];
            let flat = hdr(size, false)?;
            let depth = texture(gl, size, glow::DEPTH_COMPONENT24, glow::DEPTH_COMPONENT, glow::UNSIGNED_INT, false)?;
            gl.bind_framebuffer(glow::FRAMEBUFFER, Some(flat.fbo));
            gl.framebuffer_texture_2d(glow::FRAMEBUFFER, glow::DEPTH_ATTACHMENT, glow::TEXTURE_2D, Some(depth), 0);
            let half = size.map(|s| (s / 2).max(1));
            let mirror = hdr(half, true)?;
            let mirror_depth = gl.create_renderbuffer()?;
            gl.bind_renderbuffer(glow::RENDERBUFFER, Some(mirror_depth));
            gl.renderbuffer_storage(glow::RENDERBUFFER, glow::DEPTH_COMPONENT24, half[0], half[1]);
            gl.framebuffer_renderbuffer(glow::FRAMEBUFFER, glow::DEPTH_ATTACHMENT, glow::RENDERBUFFER, Some(mirror_depth));
            let ao = target(gl, half, glow::R8, glow::RED, glow::UNSIGNED_BYTE, false)?;
            let bloom = (0..4).map(|i| hdr(size.map(|s| (s >> (i + 1 + i32::from(i > 1) * (i - 1))).max(2)), false)).collect::<Result<_, _>>()?;
            let out = target(gl, size, glow::RGBA8, glow::RGBA, glow::UNSIGNED_BYTE, false)?;
            self.room = Some(Room { size, multi, buffers, flat, depth, mirror, mirror_depth, ao, bloom, out, id: keep });
            Ok(())
        }
    }

    fn uniform(&self, p: glow::Program, name: &str) -> Option<glow::UniformLocation> {
        // SAFETY: only asks for a number.
        unsafe { self.gl.get_uniform_location(p, name) }
    }

    unsafe fn all(&self, p: glow::Program, scene: &Scene, vp: &Mat4, above: f32) {
        let gl = &self.gl;
        unsafe {
            gl.use_program(Some(p));
            gl.uniform_matrix_4_f32_slice(self.uniform(p, "vp").as_ref(), false, &vp.to_cols_array());
            let cuts: Vec<f32> = scene.cuts.iter().flat_map(|c| c.to_array()).collect();
            gl.uniform_4_f32_slice(self.uniform(p, "cuts").as_ref(), &cuts);
            gl.uniform_1_f32(self.uniform(p, "above").as_ref(), above);
            for (f, i) in self.forms.iter().zip(&scene.insts) {
                if !i.is_empty() {
                    gl.bind_vertex_array(Some(f.array));
                    gl.draw_elements_instanced(glow::TRIANGLES, f.count, glow::UNSIGNED_INT, 0, i.len() as i32);
                }
            }
        }
    }

    unsafe fn pass(&self, p: glow::Program, to: &Target, inputs: &[(&str, glow::Texture)]) {
        let gl = &self.gl;
        unsafe {
            gl.bind_framebuffer(glow::FRAMEBUFFER, Some(to.fbo));
            gl.viewport(0, 0, to.size[0], to.size[1]);
            gl.use_program(Some(p));
            for (i, (name, t)) in inputs.iter().enumerate() {
                gl.active_texture(glow::TEXTURE0 + i as u32);
                gl.bind_texture(glow::TEXTURE_2D, Some(*t));
                gl.uniform_1_i32(self.uniform(p, name).as_ref(), i as i32);
            }
            gl.draw_arrays(glow::TRIANGLES, 0, 3);
        }
    }

    /// Draws the scene with this many points. Gives the image for the window.
    pub fn draw(&mut self, scene: &Scene, eye: &Eye, points: [u32; 2], host: &mut dyn Register) -> Result<TextureId, String> {
        let size = points.map(|p| ((p as f32 * self.finer) as i32).clamp(16, 7680));
        // SAFETY: as in `new`. The state that the window's own drawing relies on is put back at the end.
        unsafe {
            if self.room.as_ref().is_none_or(|r| r.size != size) {
                self.make_room(size, None)?;
            }
            let gl = self.gl.clone();
            let r = self.room.as_ref().ok_or("no room")?;
            for (f, i) in self.forms.iter().zip(&scene.insts) {
                gl.bind_buffer(glow::ARRAY_BUFFER, Some(f.insts));
                gl.buffer_data_u8_slice(glow::ARRAY_BUFFER, bytes(i), glow::STREAM_DRAW);
            }
            gl.disable(glow::BLEND);
            gl.disable(glow::SCISSOR_TEST);
            gl.disable(glow::CULL_FACE);
            gl.disable(glow::FRAMEBUFFER_SRGB);
            gl.enable(glow::DEPTH_TEST);
            gl.depth_func(glow::LESS);
            gl.depth_mask(true);
            gl.color_mask(true, true, true, true);
            gl.clear_depth_f32(1.0);
            gl.clear_color(0.0, 0.0, 0.0, 1.0);

            // Shadows
            let l = vec3(-0.55, 0.62, 1.05).normalize();
            let mid = vec3(0.0, 0.55, 0.45);
            let sun = glam::camera::rh::proj::opengl::orthographic(-1.45, 1.45, -1.45, 1.45, 0.1, 8.0)
                * glam::camera::rh::view::look_at_mat4(mid + l * 4.0, mid, Vec3::Z);
            gl.bind_framebuffer(glow::FRAMEBUFFER, Some(self.sun.fbo));
            gl.viewport(0, 0, SUN, SUN);
            gl.clear(glow::DEPTH_BUFFER_BIT);
            gl.enable(glow::POLYGON_OFFSET_FILL);
            gl.polygon_offset(1.5, 3.0);
            self.all(self.shadow, scene, &sun, -1.0);
            gl.disable(glow::POLYGON_OFFSET_FILL);

            // The room mirrored in the floor, then the room
            let aspect = size[0] as f32 / size[1] as f32;
            let vp = eye.matrix(aspect);
            let p = self.main;
            let u = |n: &str| self.uniform(p, n);
            for mirrored in [true, false] {
                let (fbo, s) = if mirrored { (r.mirror.fbo, r.mirror.size) } else { (r.multi, size) };
                gl.bind_framebuffer(glow::FRAMEBUFFER, Some(fbo));
                gl.viewport(0, 0, s[0], s[1]);
                gl.clear(glow::COLOR_BUFFER_BIT | glow::DEPTH_BUFFER_BIT);
                gl.disable(glow::DEPTH_TEST);
                gl.use_program(Some(self.back));
                gl.uniform_1_f32(self.uniform(self.back, "night").as_ref(), scene.night);
                gl.bind_vertex_array(Some(self.empty));
                gl.draw_arrays(glow::TRIANGLES, 0, 3);
                gl.enable(glow::DEPTH_TEST);
                gl.use_program(Some(p));
                let at = if mirrored { eye.at * vec3(1.0, 1.0, -1.0) } else { eye.at };
                gl.uniform_3_f32(u("eye").as_ref(), at.x, at.y, at.z);
                gl.uniform_matrix_4_f32_slice(u("sun").as_ref(), false, &sun.to_cols_array());
                gl.uniform_2_f32(u("size").as_ref(), s[0] as f32, s[1] as f32);
                gl.uniform_1_f32(u("flip").as_ref(), if mirrored { -1.0 } else { 1.0 });
                gl.uniform_1_f32(u("night").as_ref(), scene.night);
                gl.active_texture(glow::TEXTURE0);
                gl.bind_texture(glow::TEXTURE_2D, Some(self.sun.tex));
                gl.uniform_1_i32(u("shade").as_ref(), 0);
                gl.active_texture(glow::TEXTURE1);
                gl.bind_texture(glow::TEXTURE_2D, (!mirrored).then_some(r.mirror.tex));
                gl.uniform_1_i32(u("mirror").as_ref(), 1);
                let m = if mirrored { vp * Mat4::from_scale(vec3(1.0, 1.0, -1.0)) } else { vp };
                self.all(p, scene, &m, if mirrored { 0.0005 } else { -1.0 });
                // Light on top of everything, without covering anything
                if !scene.glow.is_empty() {
                    gl.bind_buffer(glow::ARRAY_BUFFER, Some(self.glow_buffer));
                    gl.buffer_data_u8_slice(glow::ARRAY_BUFFER, bytes(&scene.glow), glow::STREAM_DRAW);
                    gl.use_program(Some(self.glow));
                    gl.uniform_matrix_4_f32_slice(self.uniform(self.glow, "vp").as_ref(), false, &m.to_cols_array());
                    gl.enable(glow::BLEND);
                    gl.blend_equation(glow::FUNC_ADD);
                    gl.blend_func(glow::ONE, glow::ONE);
                    gl.depth_mask(false);
                    gl.bind_vertex_array(Some(self.glow_array));
                    gl.draw_arrays(glow::TRIANGLES, 0, scene.glow.len() as i32);
                    gl.depth_mask(true);
                    gl.disable(glow::BLEND);
                }
                if mirrored {
                    gl.active_texture(glow::TEXTURE1);
                    gl.bind_texture(glow::TEXTURE_2D, Some(r.mirror.tex));
                    gl.generate_mipmap(glow::TEXTURE_2D);
                }
            }
            gl.bind_framebuffer(glow::READ_FRAMEBUFFER, Some(r.multi));
            gl.bind_framebuffer(glow::DRAW_FRAMEBUFFER, Some(r.flat.fbo));
            for what in [glow::COLOR_BUFFER_BIT, glow::DEPTH_BUFFER_BIT] {
                gl.blit_framebuffer(0, 0, size[0], size[1], 0, 0, size[0], size[1], what, glow::NEAREST);
            }

            // Corners get darker, bright things shine, and the film curve
            gl.disable(glow::DEPTH_TEST);
            gl.bind_vertex_array(Some(self.empty));
            let px = |t: &Target| [1.0 / t.size[0] as f32, 1.0 / t.size[1] as f32];
            gl.use_program(Some(self.ao));
            gl.uniform_2_f32(self.uniform(self.ao, "near_far").as_ref(), 0.02, 30.0);
            let t = (0.5 * eye.open).tan();
            gl.uniform_2_f32(self.uniform(self.ao, "tang").as_ref(), t * aspect, t);
            gl.uniform_2_f32(self.uniform(self.ao, "px").as_ref(), px(&r.flat)[0], px(&r.flat)[1]);
            self.pass(self.ao, &r.ao, &[("depth", r.depth)]);
            let mut from = &r.flat;
            for (i, b) in r.bloom.iter().enumerate() {
                gl.use_program(Some(self.soft));
                let q = px(from);
                gl.uniform_2_f32(self.uniform(self.soft, "px").as_ref(), 1.5 * q[0], 1.5 * q[1]);
                gl.uniform_1_f32(self.uniform(self.soft, "k").as_ref(), if i == 0 { 1.1 } else { 0.0 });
                self.pass(self.soft, b, &[("a", from.tex)]);
                from = b;
            }
            gl.use_program(Some(self.last));
            gl.uniform_2_f32(self.uniform(self.last, "px").as_ref(), px(&r.ao)[0], px(&r.ao)[1]);
            self.pass(
                self.last,
                &r.out,
                &[("pic", r.flat.tex), ("ao", r.ao.tex), ("b0", r.bloom[0].tex), ("b1", r.bloom[1].tex), ("b2", r.bloom[2].tex), ("b3", r.bloom[3].tex)],
            );

            for i in (0..6).rev() {
                gl.active_texture(glow::TEXTURE0 + i);
                gl.bind_texture(glow::TEXTURE_2D, None);
            }
            gl.bind_vertex_array(None);
            gl.bind_framebuffer(glow::FRAMEBUFFER, None);
            gl.use_program(None);
            gl.enable(glow::BLEND);
        }
        let r = self.room.as_mut().ok_or("no room")?;
        Ok(*r.id.get_or_insert_with(|| host.register(r.out.tex)))
    }
}

pub fn inst(m: Mat4, color: [f32; 3], light: f32, rough: f32, metal: f32, cut: u32, pattern: u32) -> Inst {
    let t = m.transpose();
    let row = |v: Vec4| v.to_array();
    let c = vec4(color[0], color[1], color[2], light);
    Inst { m: [row(t.x_axis), row(t.y_axis), row(t.z_axis)], color: c.to_array(), mat: [rough, metal, cut as f32, pattern as f32] }
}
