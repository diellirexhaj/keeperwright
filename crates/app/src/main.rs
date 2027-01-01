//! Keeperwright in a window.

// Without this, Windows opens a console next to the window.
#![cfg_attr(not(debug_assertions), windows_subsystem = "windows")]

mod build;
mod chart;
mod desk;
mod gpu;
mod kit;
mod machine;
mod mesh;
mod net;
mod play;
mod shot;
mod stage;
mod work;

use desk::Desk;
use eframe::egui::{Context, IconData, TextureId, Ui, ViewportBuilder};
use eframe::glow;
use std::process::ExitCode;

struct App(Desk);

struct Host<'a>(&'a mut eframe::Frame);

impl gpu::Register for Host<'_> {
    fn register(&mut self, t: glow::Texture) -> TextureId {
        self.0.register_native_glow_texture(t)
    }
}

impl eframe::App for App {
    fn logic(&mut self, ctx: &Context, _: &mut eframe::Frame) {
        self.0.tick(ctx);
    }

    fn ui(&mut self, ui: &mut Ui, frame: &mut eframe::Frame) {
        self.0.show(ui, &mut Host(frame));
    }
}

fn icon() -> IconData {
    let read = || {
        let mut r = png::Decoder::new(std::io::Cursor::new(include_bytes!("../assets/icon.png"))).read_info().ok()?;
        let mut rgba = vec![0; r.output_buffer_size()?];
        let info = r.next_frame(&mut rgba).ok()?;
        Some(IconData { width: info.width, height: info.height, rgba })
    };
    read().unwrap_or_default()
}

fn main() -> ExitCode {
    let args: Vec<String> = std::env::args().skip(1).collect();
    // For the pictures, films and checks of this project
    let done = match args.first().map(String::as_str) {
        Some("--still") => Some(shot::still(&args[1..])),
        Some("--script") => Some(args.get(1).ok_or("which file?".to_owned()).and_then(|f| shot::script(f))),
        Some("--version") => {
            println!("keeperwright {}", env!("CARGO_PKG_VERSION"));
            Some(Ok(()))
        }
        _ => None,
    };
    if let Some(r) = done {
        return match r {
            Ok(()) => ExitCode::SUCCESS,
            Err(e) => {
                eprintln!("{e}");
                ExitCode::FAILURE
            }
        };
    }
    // One core stays free for the pictures.
    let n = std::thread::available_parallelism().map_or(2, |n| n.get());
    let _ = rayon::ThreadPoolBuilder::new().num_threads(n.saturating_sub(1).max(1)).build_global();
    let options = eframe::NativeOptions {
        viewport: ViewportBuilder::default()
            .with_title("Keeperwright")
            .with_icon(icon())
            .with_app_id("io.github.diellirexhaj.keeperwright")
            .with_inner_size([1500.0, 920.0])
            .with_min_inner_size([1120.0, 700.0]),
        centered: true,
        ..Default::default()
    };
    let ran = eframe::run_native(
        "Keeperwright",
        options,
        Box::new(|cc| {
            kit::install(&cc.egui_ctx);
            Ok(Box::new(App(Desk::new(&cc.egui_ctx, cc.gl.clone()))))
        }),
    );
    match ran {
        Ok(()) => ExitCode::SUCCESS,
        Err(e) => {
            eprintln!("The window could not be opened: {e}");
            ExitCode::FAILURE
        }
    }
}
