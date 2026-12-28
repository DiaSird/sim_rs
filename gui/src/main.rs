//! Interactive viewer for the aircraft flow solvers.

#![cfg_attr(not(debug_assertions), windows_subsystem = "windows")]

mod app;
mod camera;
mod chase;
mod colormap;
mod flight;
mod flight_view;
mod i18n;
mod pilot;
mod plot;
mod render;
mod style;
mod theory;
mod theory_view;
mod world;

use eframe::egui_wgpu::{WgpuSetup, WgpuSetupCreateNew};
use eframe::{egui, wgpu};

fn main() -> eframe::Result {
    let mut arguments = std::env::args_os().skip(1);
    let tour = arguments
        .next()
        .filter(|a| a == "--tour")
        .and_then(|_| arguments.next())
        .map(std::path::PathBuf::from)
        .map(|dir| {
            (
                dir,
                arguments.filter_map(|a| a.into_string().ok()).collect(),
            )
        });
    let mut options = eframe::NativeOptions {
        viewport: egui::ViewportBuilder::default()
            .with_inner_size([1360.0, 820.0])
            .with_min_inner_size([820.0, 520.0]),
        ..Default::default()
    };
    if tour.is_some() {
        // Work beside the screen, out of the user's way.
        options.viewport = options
            .viewport
            .with_position([-8000.0, 0.0])
            .with_active(false)
            .with_taskbar(false);
    }
    // Laptops often have a slower integrated GPU next to the fast one.
    options.wgpu_options.wgpu_setup = WgpuSetup::CreateNew(WgpuSetupCreateNew {
        power_preference: wgpu::PowerPreference::HighPerformance,
        ..WgpuSetupCreateNew::without_display_handle()
    });
    let title = i18n::Translator::new(i18n::Language::default())
        .t("app.title")
        .to_owned();
    eframe::run_native(
        &title,
        options,
        Box::new(|cc| Ok(Box::new(app::App::new(cc, tour)?))),
    )
}
