//! Firmware of the goalkeeper for a Raspberry Pi Pico 2.
//!
//! The planner, the controller and the safety states come from `keeperwright-control`, the same code
//! that runs in the simulation. This file only connects them to pins. NOT YET TRIED ON A REAL MACHINE.
//!
//! GP0/GP1    UART to the computer, 921 600 baud
//! GP4/GP5    UART to the motor driver (ASCII protocol of an ODrive), 921 600 baud
//! GP10       second contact of the stop button. The first one cuts the motor supply itself
//! GP11/GP12  end switches left and right
//! GP25       lamp: on = ready, off = off or fault
//!
//! All switches open when pressed and pull to ground otherwise, so a broken wire counts as pressed.
#![no_std]
#![no_main]

use core::fmt::Write as _;
use embassy_executor::Spawner;
use embassy_rp::gpio::{Input, Level, Output, Pull};
use embassy_rp::peripherals::{UART0, UART1};
use embassy_rp::uart::{BufferedInterruptHandler, BufferedUart, Config};
use embassy_rp::watchdog::Watchdog;
use embassy_rp::{bind_interrupts, uart};
use embassy_time::{Duration, Ticker, with_timeout};
use embedded_io_async::{Read, Write};
use heapless::String;
use keeperwright_control::link::{Kind, Reader, reading};
use keeperwright_control::{Gains, Inputs, Keeper, Limits, Plant, State};

/// A bug stops the loop, and the watchdog restarts the chip 20 ms later.
#[panic_handler]
fn panic(_: &core::panic::PanicInfo) -> ! {
    loop {
        cortex_m::asm::nop();
    }
}

bind_interrupts!(struct Irqs {
    UART0_IRQ => BufferedInterruptHandler<UART0>;
    UART1_IRQ => BufferedInterruptHandler<UART1>;
});

// ---- Edit from here: numbers of your machine. The app writes them for your design. ----
/// Metres of belt for one turn: 20 teeth of 5 mm.
const METRES_PER_TURN: f32 = 0.100;
/// Newton metres for one ampere.
const TORQUE_PER_AMP: f32 = 0.0306;
/// Start slowly. The full values are 4.5 m/s, 60 m/s² and 40 A.
const LIMITS: Limits = Limits { travel: 0.37, speed: 0.5, accel: 5.0, current: 8.0, follow_error: 0.05 };
const PLANT: Plant = Plant { mass: 0.88, force_per_amp: 1.92, friction: 4.0 };
const GAINS: Gains = Gains { position: 55.0, speed: 130.0 };
// ---- to here ----

/// Asks the driver for place and speed. Nothing useful within 0.7 ms counts as a broken sensor.
async fn ask(driver: &mut BufferedUart) -> Option<(f32, f32)> {
    driver.write_all(b"f 0\n").await.ok()?;
    let mut line: String<48> = String::new();
    let read = async {
        loop {
            let mut b = [0u8; 1];
            driver.read(&mut b).await.ok()?;
            if b[0] == b'\n' {
                return reading(&line);
            }
            line.push(b[0] as char).ok()?;
        }
    };
    with_timeout(Duration::from_micros(700), read).await.ok().flatten()
}

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let p = embassy_rp::init(Default::default());
    let mut config = Config::default();
    config.baudrate = 921_600;
    static mut BUFFERS: [[u8; 256]; 4] = [[0; 256]; 4];
    // SAFETY: `main` runs once, and nothing else knows this name.
    #[allow(static_mut_refs)]
    let [a, b, c, d] = unsafe { &mut BUFFERS };
    let mut computer: uart::BufferedUart = BufferedUart::new(p.UART0, p.PIN_0, p.PIN_1, Irqs, a, b, config);
    let mut driver: uart::BufferedUart = BufferedUart::new(p.UART1, p.PIN_4, p.PIN_5, Irqs, c, d, config);
    let stop = Input::new(p.PIN_10, Pull::Up);
    let left = Input::new(p.PIN_11, Pull::Up);
    let right = Input::new(p.PIN_12, Pull::Up);
    let mut lamp = Output::new(p.PIN_25, Level::Low);

    let mut keeper = Keeper::new(LIMITS, PLANT, GAINS);
    let mut reader = Reader::default();
    let mut bad = 0u32;
    let mut last = Inputs::default();

    // If this loop hangs, the chip restarts and the driver loses its orders. Set the driver's own watchdog too.
    let mut dog = Watchdog::new(p.WATCHDOG);
    dog.start(Duration::from_millis(20));
    let mut tick = Ticker::every(Duration::from_millis(1));
    loop {
        tick.next().await;
        dog.feed(Duration::from_millis(20));

        // Orders from the computer: take what is there, never wait for it.
        let mut bytes = [0u8; 32];
        if let Ok(Ok(n)) = with_timeout(Duration::from_micros(1), computer.read(&mut bytes)).await {
            for m in bytes[..n].iter().filter_map(|b| reader.push(*b)) {
                match m.kind {
                    Kind::Aim => keeper.aim(m.place),
                    Kind::Alive => keeper.aim(keeper.target()),
                    Kind::Arm => keeper.arm(),
                    Kind::Reset => keeper.reset(),
                }
            }
        }

        // One lost answer is covered by the last known speed, three in a row are a fault.
        match ask(&mut driver).await {
            Some((turns, speed)) => {
                bad = 0;
                (last.x, last.v) = (turns * METRES_PER_TURN, speed * METRES_PER_TURN);
            }
            None => {
                bad += 1;
                last.x += last.v * 0.001;
            }
        }
        let inputs = Inputs { x: if bad >= 3 { f32::NAN } else { last.x }, v: last.v, stop: stop.is_high(), left_end: left.is_high(), right_end: right.is_high() };
        let amps = keeper.step(&inputs);

        let mut order: String<32> = String::new();
        let _ = writeln!(order, "c 0 {:.4}", amps * TORQUE_PER_AMP);
        let _ = driver.write_all(order.as_bytes()).await;
        lamp.set_level(if keeper.state == State::Ready { Level::High } else { Level::Low });
    }
}
