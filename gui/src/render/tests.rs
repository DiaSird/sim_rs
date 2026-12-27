use super::mesh::{SmoothBody, style};
use super::*;
use crate::camera::OrbitCamera;
use sim_core::aircraft::Catalog;
use sim_core::detail::Engine;
use sim_core::geometry::build_surface;

fn gpu() -> Option<(wgpu::Device, wgpu::Queue)> {
    let instance = wgpu::Instance::new(wgpu::InstanceDescriptor::new_without_display_handle());
    let adapter =
        pollster::block_on(instance.request_adapter(&wgpu::RequestAdapterOptions::default()));
    let Ok(adapter) = adapter else {
        println!("SKIPPED: no graphics adapter");
        return None;
    };
    println!("adapter: {}", adapter.get_info().name);
    Some(pollster::block_on(adapter.request_device(&wgpu::DeviceDescriptor::default())).unwrap())
}

fn look(camera: &OrbitCamera, [w, h]: [u32; 2]) -> Look {
    Look {
        view_proj: camera.view_proj(w as f32 / h.max(1) as f32),
        light: light(true),
        eye: camera.eye().extend(1.0),
        clip: Vec4::new(0.0, 1.0, 0.0, 0.0),
        windows: Vec4::new(0.0, 1.0, 1.0, 0.0),
        body: Vec4::ONE,
        ..Look::zeroed()
    }
}

fn read(renderer: &SceneRenderer, [w, h]: [u32; 2]) -> Vec<[u8; 4]> {
    // 320 pixels make rows of 1280 bytes, a multiple of the required 256.
    let buffer = renderer.device.create_buffer(&wgpu::BufferDescriptor {
        label: None,
        size: u64::from(w * h * 4),
        usage: wgpu::BufferUsages::COPY_DST | wgpu::BufferUsages::MAP_READ,
        mapped_at_creation: false,
    });
    let mut encoder = renderer
        .device
        .create_command_encoder(&wgpu::CommandEncoderDescriptor::default());
    encoder.copy_texture_to_buffer(
        renderer
            .target
            .as_ref()
            .unwrap()
            .output
            .texture()
            .as_image_copy(),
        wgpu::TexelCopyBufferInfo {
            buffer: &buffer,
            layout: wgpu::TexelCopyBufferLayout {
                offset: 0,
                bytes_per_row: Some(w * 4),
                rows_per_image: None,
            },
        },
        wgpu::Extent3d {
            width: w,
            height: h,
            depth_or_array_layers: 1,
        },
    );
    renderer.queue.submit([encoder.finish()]);
    buffer
        .slice(..)
        .map_async(wgpu::MapMode::Read, |r| r.unwrap());
    renderer
        .device
        .poll(wgpu::PollType::wait_indefinitely())
        .unwrap();
    let bytes = buffer.slice(..).get_mapped_range().unwrap().to_vec();
    bytes.as_chunks::<4>().0.to_vec()
}

/// Share of pixels that differ from the background in the corner.
fn coverage(renderer: &SceneRenderer, size: [u32; 2]) -> f32 {
    let pixels = read(renderer, size);
    pixels.iter().filter(|p| **p != pixels[0]).count() as f32 / pixels.len() as f32
}

#[test]
fn renders_aircraft_and_interiors_offscreen() {
    let Some((device, queue)) = gpu() else { return };
    let size = [320, 240];
    for spec in &Catalog::load(None).aircraft {
        let mut renderer = SceneRenderer::new(&device, &queue);
        let model = build_surface(spec);
        let (lo, hi) = model.bounds();
        let mut body = SmoothBody::new(
            &model,
            |p| if p == 0 { style::FUSELAGE } else { style::LIT },
        );
        body.paint(|_| [240, 240, 240, 255]);
        renderer.set(Layer::Body, &body.mesh);
        renderer.render(size, &look(&OrbitCamera::frame(lo, hi), size));
        // Wings and tail are thin from this side, so even a tight frame stays mostly empty.
        let share = coverage(&renderer, size);
        assert!(share > 0.03, "{} {share}", spec.id);

        renderer.set(Layer::Body, &Mesh::default());
        let x = spec.wing.root_x.value as f32;
        renderer.set(Layer::Interior, &cabin::furniture(spec, x, |_| None));
        let (from, to) = cabin::extent(spec, x);
        let camera = OrbitCamera::frame(Vec3::new(from, -2.0, -1.0), Vec3::new(to, 2.0, 1.5));
        renderer.render(size, &look(&camera, size));
        let share = coverage(&renderer, size);
        assert!(share > 0.05, "{} {share}", spec.id);

        let engine = Engine::new(spec, 0.0, 0.0, 1.0);
        let length = spec.nacelle.length.value as f32;
        renderer.set(
            Layer::Interior,
            &engine::cutaway(&engine, Vec3::ZERO, length, |s, _| {
                engine::metal(s.component)
            }),
        );
        let r = spec.nacelle.diameter.value as f32 / 2.0;
        let camera = OrbitCamera::frame(Vec3::new(0.0, -r, -r), Vec3::new(length, r, r));
        renderer.render(size, &look(&camera, size));
        let share = coverage(&renderer, size);
        assert!(share > 0.05, "{} {share}", spec.id);
    }
}

#[test]
fn zero_size_does_not_panic() {
    let Some((device, queue)) = gpu() else { return };
    let mut renderer = SceneRenderer::new(&device, &queue);
    let look = look(&OrbitCamera::frame(Vec3::ZERO, Vec3::ONE), [1, 1]);
    assert!(renderer.render([0, 0], &look).1);
    assert!(!renderer.render([0, 0], &look).1);
    assert!(renderer.render([64, 0], &look).1);
}
