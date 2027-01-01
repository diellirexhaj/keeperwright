//! Everything about the goalkeeper that is not drawing. Metres, seconds, kilograms, amperes, 64 bits.
//!
//! x: to the right as the robot sees it, so to the left for the shooter. y: from the goal line towards the shooter. z: up.
#![forbid(unsafe_code)]

pub mod ball;
pub mod bench;
pub mod calib;
pub mod design;
pub mod drive;
pub mod filter;
pub mod rng;
pub mod shot;
pub mod vision;

pub type V3 = [f64; 3];

pub fn add(a: V3, b: V3) -> V3 {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}
pub fn sub(a: V3, b: V3) -> V3 {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}
pub fn mul(a: V3, k: f64) -> V3 {
    [a[0] * k, a[1] * k, a[2] * k]
}
pub fn dot(a: V3, b: V3) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}
pub fn cross(a: V3, b: V3) -> V3 {
    [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]
}
pub fn len(a: V3) -> f64 {
    dot(a, a).sqrt()
}

/// The goal: small enough for a table saw and a car boot, large enough that a fast shot is hard.
pub const GOAL_W: f64 = 1.0;
pub const GOAL_H: f64 = 0.6;
/// The shots come from this line. Two metres, so that the whole thing fits into a room.
pub const SHOT_Y: f64 = 2.0;
/// The front of the blocker.
pub const FACE_Y: f64 = 0.10;
/// Where the middle of the ball is when it touches the blocker.
pub const PLANE_Y: f64 = FACE_Y + ball::RADIUS;
