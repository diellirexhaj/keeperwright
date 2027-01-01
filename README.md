# Keeperwright

A robot goalkeeper that a student could build: designed, simulated and controlled in one program, all in Rust.
A camera sees the ball, the program predicts where it will cross the line, and a motor on a belt has to be there first.
You see the whole race in milliseconds, and you can shoot at it yourself.

**Nothing of this is built yet.** Every number below comes from a simulation. The firmware has not run on a chip.

![The keeper 78 ms after the kick](media/1-save.png)

## Film

<a href="https://github.com/diellirexhaj/keeperwright/blob/main/media/save.mp4"><img src="media/film.jpg" width="720" alt="An orange goalkeeper machine in a small goal at dusk, marked as an AI-generated clip, with a play button"></a>

Click the picture to play it. The first three seconds are an AI-generated clip and it says so. Everything after that comes from the program.

## Try it

Download `keeperwright-windows-x64.zip` from the [releases](https://github.com/diellirexhaj/keeperwright/releases), unpack it and start `keeperwright.exe`.
The file is not signed, so Windows may show "Windows protected your PC": choose *More info*, then *Run anyway*. A hard shot is already running. Press **Take a shot**, aim with the mouse, hold the button for speed, let go.

- **Play**: three goals out of five beat the robot. Every shot shows who used up the time: camera, prediction, cable, motor or belt.
- **Machine**: 3,426 modelled parts. Pull it apart, cut the motor open, point at a part to read its name.
- **Test & train**: thousands of shots the robot has never seen, by speed and by place, and a training that changes five settings.
- **Design**: another motor, camera, supply or pulley, and what it does to the save rate.
- **Build**: parts with estimated prices, wiring, firmware with the numbers of your design, a camera calibration to practise on, safety.

## Why this size

The goal is 1.0 x 0.6 m, the ball a soft 100 mm foam ball of 30 g, shot from 2 m. That fits in a room and hurts nobody.
The blocker is as high as the goal, so one motor and one belt are enough: it only has to know left or right.
A full-size goal is 7.32 m wide and needs a very different machine.

## How good is it, in the simulation

6,000 shots from 4 to 30 m/s to random places, with random spin. None of them was used for tuning.
`cargo run --release -p keeperwright-engine --example measure` prints this again ([docs/measured.txt](docs/measured.txt)). A shot counts as saved when the blocker covers the place where the ball crosses;
whether the ball then bounces off cleanly is not simulated.

| | |
|---|---|
| Saved | 85.9 % ± 0.9 |
| Impossible for this motor, even with perfect knowledge after the first picture | 11.9 % |
| Possible, but the prediction got sure too late | 2.2 % |
| The prediction was wrong at the end | 4 shots of 6,000, all slow ones |
| Saved up to 16 m/s | 99.8 % |
| Saved at 20 to 22 m/s | 81.2 % ± 3.6 |
| Saved at 28 to 30 m/s | 55.1 % ± 4.5 |

Motor and camera together, 2,000 shots each, saved in %:

| | Webcam 30 fps | Pi 60 fps | 200 fps | 500 fps |
|---|---|---|---|---|
| NEMA 17 stepper | 52.4 | 61.3 | 69.6 | 72.2 |
| NEMA 23 stepper | 44.5 | 49.5 | 53.4 | 54.8 |
| NEMA 23 servo 180 W | 61.1 | 76.6 | 90.6 | 94.1 |
| **BLDC 5065 (standard)** | 59.4 | 72.5 | **86.5** | 89.7 |
| BLDC 6374 | 61.8 | 78.2 | 92.8 | 95.9 |

The larger stepper is worse than the small one here: its force falls early with speed, and all motors were given the same pulley.

## What is simulated

- **Ball**: drag, spin (Magnus force), bounce with friction and spin.
- **Camera**: position, lens, exposure, motion blur, noise of the light, delay of the cable, and what the rail hides. A small part of every picture is really drawn, and a detector finds the ball in it.
- **Prediction**: with every picture, a whole flight with spin and bounce is fitted to all pictures so far. It gives a place and how sure it is, and the keeper moves when it is sure enough. How far off it is: [docs/prediction.txt](docs/prediction.txt).
- **Drive**: voltage, coil resistance and inductance, back-EMF, current limit, rotor inertia, a belt that stretches, friction. Current control at 20 kHz, motion control at 1 kHz.
- **Control**: a planner with limited speed and acceleration, a controller, and safe states. It is the same `no_std` crate that the firmware uses.

## What it does not know

- Nothing was compared with a real machine. Friction, belt stiffness and the behaviour of the foam ball are estimates.
- Motor and camera data are typical values for such parts, not measured ones. Prices are estimates.
- The prediction is too careful with most shots and too sure of a few. With one camera its height is much worse than its left and right.
- The search for the ball in the full picture is assumed to work. Only the measuring in a window around it is simulated.
- The webcam is modelled without a rolling shutter, so it is worse in reality.
- The arm of the camera does not shake in the simulation. A real one will.
- The firmware is written for a Raspberry Pi Pico 2 and a driver with the ODrive text protocol. It compiles for the chip (48 KB), but it has **never run on one**.

## Others who built one

- [RoboKeeper](https://www.robokeeper.com/), the commercial one for events: a full-size turning figure, two cameras. Its site gives a reaction time, but I found no measured save rate.
- [Delbruck and Lang, 2013](https://pmc.ncbi.nlm.nih.gov/articles/PMC3836084): a small arm with an event camera against rolling balls, with about 2 ms latency. A real machine, and much faster eyes than this one.
- [Ping-pong goalkeeper, Duke University](https://sites.duke.edu/memscapstone/?p=26083): steppers, Arduino and a webcam.
- [Goalkeeper with a robot arm and a depth camera](https://github.com/mmorales45/final-project-robokeeper), a [table football keeper](https://forums.openmv.io/t/automated-foosball-goalkeeper/11663), a [humanoid](https://arxiv.org/html/2510.18002v1) and a [four-legged goalkeeper](https://arxiv.org/pdf/2210.04435.pdf).

They exist and this one does not. What Keeperwright adds is the design side: choose the parts, see the time budget and the save rate change,
and see for every goal whether the camera, the prediction or the motor was to blame.

## Build it from source

```
cargo run --release -p keeperwright-app
cargo test --workspace
```

Firmware: `rustup target add thumbv8m.main-none-eabihf`, then `cargo build --release` in `firmware/`. Every limit in it starts low on purpose.

`crates/control` planner, controller, safety, protocol · `crates/engine` ball, camera, prediction, drive, tests ·
`crates/app` window and 3D · `firmware` for the chip · `docs` parts, calibration, safety.

Before you build the machine, read [docs/safety.md](docs/safety.md). It moves 0.9 kg at 4.5 m/s, and that breaks fingers.

The pictures come from the program itself. Only the first three seconds of `media/save.mp4` are an AI-generated clip, made from a render of this model, and it says so.

MIT licence. Other people's work: [THIRD-PARTY.md](THIRD-PARTY.md).
