//! 3D pictures inside the user interface.

use super::mesh::Mesh;
use super::{Layer, Look, SceneRenderer};
use crate::camera::OrbitCamera;
use eframe::egui::{self, Color32, PointerButton, Pos2, Rect, Sense, pos2, vec2};
use eframe::{egui_wgpu::RenderState, wgpu};
use glam::{Mat4, Vec2, Vec3, Vec4};

/// A renderer whose picture egui can show.
pub struct Canvas {
    gpu: RenderState,
    pub renderer: SceneRenderer,
    texture: Option<egui::TextureId>,
}

impl Canvas {
    pub fn new(gpu: RenderState) -> Self {
        Self {
            renderer: SceneRenderer::new(&gpu.device, &gpu.queue),
            gpu,
            texture: None,
        }
    }

    pub fn draw(&mut self, size: [u32; 2], look: &Look) -> egui::TextureId {
        let (view, recreated) = self.renderer.render(size, look);
        let id = match self.texture {
            Some(id) if !recreated => id,
            old => {
                let mut target = self.gpu.renderer.write();
                let (device, filter) = (&self.gpu.device, wgpu::FilterMode::Linear);
                if let Some(id) = old {
                    target.update_egui_texture_from_wgpu_texture(device, view, filter, id);
                    id
                } else {
                    target.register_native_texture(device, view, filter)
                }
            }
        };
        self.texture = Some(id);
        id
    }
}

/// Where points of the scene appear on the screen.
pub struct Projection {
    matrix: Mat4,
    pub rect: Rect,
}

impl Projection {
    pub fn at(&self, point: Vec3) -> Pos2 {
        let p = self.matrix.project_point3(point);
        let unit = vec2(f32::midpoint(p.x, 1.0), f32::midpoint(-p.y, 1.0));
        self.rect.min + unit * self.rect.size()
    }
}

/// How a scene is shown.
pub struct Scene<'a> {
    pub height: f32,
    /// Camera for a picture of the given aspect, until the user moves it.
    pub start: &'a dyn Fn(f32) -> OrbitCamera,
    /// Rigid motion from the coordinates of the meshes to those of the camera.
    pub motion: Mat4,
    /// Light and paint.
    pub look: Look,
    /// Zoom with the plain wheel. Pages that scroll need Ctrl and the wheel instead.
    pub wheel: bool,
}

/// A 3D picture that the user can turn, move and zoom.
pub struct Viewport {
    canvas: Canvas,
    camera: Option<OrbitCamera>,
}

impl Viewport {
    pub fn new(gpu: RenderState) -> Self {
        Self {
            canvas: Canvas::new(gpu),
            camera: None,
        }
    }

    pub fn set(&mut self, layer: Layer, mesh: &Mesh) {
        self.canvas.renderer.set(layer, mesh);
    }

    /// Returns to the initial camera.
    pub const fn reset(&mut self) {
        self.camera = None;
    }

    /// Draws the scene over the available width. Returns nothing while it is scrolled away.
    pub fn show(&mut self, ui: &mut egui::Ui, scene: &Scene<'_>) -> Option<Projection> {
        let size = vec2(ui.available_width(), scene.height.max(1.0));
        let (rect, response) = ui.allocate_exact_size(size, Sense::click_and_drag());
        if !ui.is_rect_visible(rect) || rect.width() < 1.0 {
            return None;
        }
        let aspect = rect.width() / rect.height();
        if response.double_clicked() {
            self.camera = None;
        }
        let mut camera = self.camera.unwrap_or_else(|| (scene.start)(aspect));
        let drag = response.drag_delta();
        let drag = Vec2::new(drag.x, drag.y);
        let zoom = if !response.hovered() {
            1.0
        } else if scene.wheel {
            ui.input(|i| (i.smooth_scroll_delta.y * 0.003).exp() * i.zoom_delta())
        } else {
            ui.input(egui::InputState::zoom_delta)
        };
        if drag != Vec2::ZERO || (zoom - 1.0).abs() > 1e-6 {
            if response.dragged_by(PointerButton::Primary) {
                camera.orbit(drag);
            } else if response.dragged() {
                camera.pan(drag / rect.height());
            }
            camera.zoom(zoom);
            self.camera = Some(camera);
        }
        let matrix = camera.view_proj(aspect) * scene.motion;
        let back = scene.motion.inverse();
        let light = back.transform_vector3(scene.look.light.truncate());
        let look = Look {
            view_proj: matrix,
            eye: back.transform_point3(camera.eye()).extend(1.0),
            light: light.normalize_or_zero().extend(scene.look.light.w),
            clip: Vec4::W,
            ..scene.look
        };
        let scale = ui.ctx().pixels_per_point();
        let pixels = [rect.width(), rect.height()].map(|v| (v * scale).round().max(1.0) as u32);
        let texture = self.canvas.draw(pixels, &look);
        let uv = Rect::from_min_max(pos2(0.0, 0.0), pos2(1.0, 1.0));
        ui.painter().image(texture, rect, uv, Color32::WHITE);
        Some(Projection { matrix, rect })
    }
}
