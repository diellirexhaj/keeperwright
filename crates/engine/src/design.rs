//! What can be built: motors, cameras, and the machine made of them. Data of the parts are typical values
//! of their kind, not the data sheet of one product. Prices are estimates.

use keeperwright_control::{Gains, Limits, Plant};

#[derive(Clone, Debug, PartialEq)]
pub struct Motor {
    pub name: &'static str,
    pub note: &'static str,
    /// Newton metres per ampere, and volts per rad/s.
    pub kt: f64,
    pub ohm: f64,
    pub henry: f64,
    /// Rotor inertia in kg m².
    pub inertia: f64,
    pub pole_pairs: f64,
    /// Peak for a second or two.
    pub amps: f64,
    /// Highest supply that its usual driver takes.
    pub volts: f64,
    pub euro: f64,
}

pub const MOTORS: [Motor; 5] = [
    Motor {
        name: "NEMA 17 stepper",
        note: "The motor of a 3D printer, here with an encoder",
        kt: 0.25,
        ohm: 1.5,
        henry: 2.8e-3,
        inertia: 6.8e-6,
        pole_pairs: 50.0,
        amps: 2.0,
        volts: 36.0,
        euro: 45.0,
    },
    Motor {
        name: "NEMA 23 stepper",
        note: "The motor of a small milling machine",
        kt: 0.68,
        ohm: 1.1,
        henry: 5.4e-3,
        inertia: 4.8e-5,
        pole_pairs: 50.0,
        amps: 2.8,
        volts: 48.0,
        euro: 85.0,
    },
    Motor {
        name: "NEMA 23 servo 180 W",
        note: "Closed box with driver and encoder inside",
        kt: 0.095,
        ohm: 0.45,
        henry: 1.2e-3,
        inertia: 3.0e-5,
        pole_pairs: 4.0,
        amps: 16.0,
        volts: 48.0,
        euro: 190.0,
    },
    Motor {
        name: "BLDC 5065, 270 KV",
        note: "Outrunner of an electric skateboard",
        kt: 0.0306,
        ohm: 0.039,
        henry: 1.6e-5,
        inertia: 7.5e-5,
        pole_pairs: 7.0,
        amps: 40.0,
        volts: 48.0,
        euro: 75.0,
    },
    Motor {
        name: "BLDC 6374, 150 KV",
        note: "The larger one. More force, heavier rotor",
        kt: 0.0551,
        ohm: 0.039,
        henry: 2.5e-5,
        inertia: 2.0e-4,
        pole_pairs: 7.0,
        amps: 60.0,
        volts: 48.0,
        euro: 105.0,
    },
];

#[derive(Clone, Debug, PartialEq)]
pub struct CameraKind {
    pub name: &'static str,
    pub note: &'static str,
    pub size: [f64; 2],
    pub fps: f64,
    pub exposure: f64,
    /// From the end of the exposure until the picture is in the computer.
    pub transfer: f64,
    /// Sensitivity, with lens and lamp.
    pub light: f64,
    pub euro: f64,
}

pub const CAMERAS: [CameraKind; 4] = [
    CameraKind {
        name: "Webcam, 30 fps",
        note: "What is lying around at home",
        size: [1280.0, 720.0],
        fps: 30.0,
        exposure: 5e-3,
        transfer: 35e-3,
        light: 0.5,
        euro: 30.0,
    },
    CameraKind {
        name: "Pi global shutter, 60 fps",
        note: "IMX296 on a Raspberry Pi",
        size: [1456.0, 1088.0],
        fps: 60.0,
        exposure: 2e-3,
        transfer: 20e-3,
        light: 1.0,
        euro: 75.0,
    },
    CameraKind {
        name: "OV9281 USB, 200 fps",
        note: "Small global shutter camera, 640 x 400",
        size: [640.0, 400.0],
        fps: 200.0,
        exposure: 1e-3,
        transfer: 8e-3,
        light: 0.8,
        euro: 60.0,
    },
    CameraKind {
        name: "Machine vision, 500 fps",
        note: "IMX287 kind over USB 3, 720 x 540",
        size: [720.0, 540.0],
        fps: 500.0,
        exposure: 0.7e-3,
        transfer: 3.4e-3,
        light: 1.2,
        euro: 420.0,
    },
];

pub const SUPPLIES: [f64; 3] = [24.0, 36.0, 48.0];

/// One machine with all its settings.
#[derive(Clone, Debug, PartialEq)]
pub struct Design {
    pub motor: usize,
    pub camera: usize,
    pub cameras: usize,
    pub volts: f64,
    /// Teeth of the pulley, 5 mm each.
    pub teeth: u32,
    /// Width of the blocker in metres.
    pub blocker: f64,
    /// Share of the possible acceleration that is used. The rest is for control.
    pub push: f64,
    pub speed: f64,
    pub gains: [f64; 2],
    /// Starts to move when the prediction is this sure, in metres.
    pub sure: f64,
    /// How little the prediction trusts its own physics.
    pub drift: f64,
}

impl Default for Design {
    fn default() -> Self {
        Self { motor: 3, camera: 2, cameras: 1, volts: 36.0, teeth: 20, blocker: 0.24, push: 0.75, speed: 4.5, gains: [55.0, 130.0], sure: 0.16, drift: 0.35 }
    }
}

/// Belt HTD 5M, 15 mm wide: more than this and teeth jump.
const BELT_LIMIT: f64 = 300.0;
/// Two spans of 0.6 m of glass fibre belt, carriage in the middle.
pub const BELT_STIFF: f64 = 1.2e5;
pub const BELT_DAMP: f64 = 90.0;

impl Design {
    pub fn motor(&self) -> &'static Motor {
        &MOTORS[self.motor]
    }

    pub fn camera(&self) -> &'static CameraKind {
        &CAMERAS[self.camera]
    }

    pub fn pulley(&self) -> f64 {
        f64::from(self.teeth) * 0.005 / std::f64::consts::TAU
    }

    pub fn supply(&self) -> f64 {
        self.volts.min(self.motor().volts)
    }

    /// Carriage, wheels, two carbon tubes and a foam plate of the full goal height.
    pub fn carriage(&self) -> f64 {
        0.26 + 1.15 * self.blocker
    }

    /// Rotor and two aluminium pulleys, seen at the belt.
    pub fn turning(&self) -> f64 {
        let r = self.pulley();
        let pulley = 0.5 * std::f64::consts::PI * 2700.0 * 0.021 * r.powi(4);
        (self.motor().inertia + 2.0 * pulley) / (r * r)
    }

    pub fn friction(&self) -> f64 {
        4.0
    }

    pub fn travel(&self) -> f64 {
        0.5 * (0.98 - self.blocker)
    }

    pub fn plant(&self) -> Plant {
        Plant { mass: (self.carriage() + self.turning()) as f32, force_per_amp: (self.motor().kt / self.pulley()) as f32, friction: self.friction() as f32 }
    }

    /// Current that motor and belt both stand.
    pub fn amps(&self) -> f64 {
        self.motor().amps.min(BELT_LIMIT * self.pulley() / self.motor().kt)
    }

    /// Speed at which the supply still has a fifth of its voltage left to push. Steppers with their many poles need much of it for themselves.
    pub fn top_speed(&self) -> f64 {
        let m = self.motor();
        let v = 0.95 * self.supply();
        let i = 0.6 * self.amps();
        // (R i + ke w)² + (p w L i)² = v²
        let (a, b, c) = (m.kt.powi(2) + (m.pole_pairs * m.henry * i).powi(2), 2.0 * m.ohm * i * m.kt, (m.ohm * i).powi(2) - v * v);
        let w = ((b * b - 4.0 * a * c).max(0.0).sqrt() - b) / (2.0 * a);
        (0.9 * w * self.pulley()).max(0.05)
    }

    pub fn limits(&self) -> Limits {
        let p = self.plant();
        let speed = self.speed.min(self.top_speed());
        let force = self.amps() * f64::from(p.force_per_amp) - self.friction();
        let accel = (self.push * force / f64::from(p.mass)).clamp(1.0, 120.0);
        Limits { travel: self.travel() as f32, speed: speed as f32, accel: accel as f32, current: self.amps() as f32, follow_error: 0.10 }
    }

    pub fn control_gains(&self) -> Gains {
        Gains { position: self.gains[0] as f32, speed: self.gains[1] as f32 }
    }

    pub fn energy(&self) -> f64 {
        0.5 * (self.carriage() + self.turning()) * f64::from(self.limits().speed).powi(2)
    }

    /// How far the ball may be beside the middle of the blocker and still be stopped. At the edge the ball
    /// bounces off at an angle; it still turns back while the straight part of the hit is large enough.
    pub fn reach(&self) -> f64 {
        let e = 0.5f64;
        0.5 * self.blocker + crate::ball::RADIUS * (e / (1.0 + e)).sqrt()
    }

    /// Estimated price of all parts, the same sum as the list in docs/parts.csv.
    pub fn euro(&self) -> f64 {
        let driver = match self.motor {
            0 => 25.0,
            1 => 45.0,
            2 => 0.0,
            _ => 130.0,
        };
        let supply = [35.0, 45.0, 55.0][SUPPLIES.iter().position(|v| *v >= self.volts).unwrap_or(2)];
        self.motor().euro + driver + supply + self.camera().euro * self.cameras as f64 + 551.0
    }
}
