//! Draws the scene into an offscreen texture that egui shows behind the panels.

pub mod cabin;
pub mod diagram;
pub mod engine;
pub mod field;
pub mod grid;
pub mod mesh;
#[cfg(test)]
mod tests;
pub mod viewport;

use bytemuck::{Pod, Zeroable, cast_slice};
use eframe::wgpu;
use glam::{Mat4, Vec3, Vec4};
use mesh::{Mesh, Rgba, Vertex};
use wgpu::util::DeviceExt as _;

const COLOR: wgpu::TextureFormat = wgpu::TextureFormat::Rgba8Unorm;
const DEPTH: wgpu::TextureFormat = wgpu::TextureFormat::Depth32Float;
const SAMPLES: u32 = 4;
const BACKGROUND: wgpu::Color = wgpu::Color {
    r: 0.075,
    g: 0.11,
    b: 0.17,
    a: 1.0,
};

/// Shader input besides the geometry. The layout matches `Scene` in `scene.wgsl`.
#[repr(C)]
#[derive(Clone, Copy, Debug, Pod, Zeroable)]
pub struct Look {
    pub view_proj: Mat4,
    pub light: Vec4,
    pub eye: Vec4,
    pub clip: Vec4,
    pub belly: Vec4,
    pub stripe: Vec4,
    pub body: Vec4,
    pub windows: Vec4,
    pub openings: Vec4,
    pub doors: Vec4,
}

/// Parts of the scene that are replaced independently, in drawing order.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Layer {
    Body,
    Interior,
    /// Slices, blended over the rest.
    Slice,
    /// Pairs of points, drawn as thin lines over the surfaces they lie on.
    Lines,
}

impl Layer {
    pub const ALL: [Self; 4] = [Self::Body, Self::Interior, Self::Slice, Self::Lines];
}

struct Target {
    size: [u32; 2],
    color: wgpu::TextureView,
    depth: wgpu::TextureView,
    output: wgpu::TextureView,
}

struct Buffers {
    vertices: wgpu::Buffer,
    colors: wgpu::Buffer,
    count: u32,
}

pub struct SceneRenderer {
    device: wgpu::Device,
    queue: wgpu::Queue,
    solid: wgpu::RenderPipeline,
    blended: wgpu::RenderPipeline,
    lines: wgpu::RenderPipeline,
    uniform: wgpu::Buffer,
    bind_group: wgpu::BindGroup,
    target: Option<Target>,
    layers: [Option<Buffers>; 4],
}

fn pipeline(
    device: &wgpu::Device,
    shader: &wgpu::ShaderModule,
    layout: &wgpu::PipelineLayout,
    layer: Layer,
) -> wgpu::RenderPipeline {
    let blend = matches!(layer, Layer::Slice | Layer::Lines);
    let lines = layer == Layer::Lines;
    let vertex = wgpu::VertexBufferLayout {
        array_stride: size_of::<Vertex>() as u64,
        step_mode: wgpu::VertexStepMode::Vertex,
        attributes: &wgpu::vertex_attr_array![0 => Float32x3, 1 => Float32x3, 2 => Uint32],
    };
    let color = wgpu::VertexBufferLayout {
        array_stride: size_of::<Rgba>() as u64,
        step_mode: wgpu::VertexStepMode::Vertex,
        attributes: &wgpu::vertex_attr_array![3 => Unorm8x4],
    };
    device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
        label: Some("scene"),
        layout: Some(layout),
        vertex: wgpu::VertexState {
            module: shader,
            entry_point: Some(if lines { "line_vertex" } else { "vertex" }),
            compilation_options: wgpu::PipelineCompilationOptions::default(),
            buffers: &[Some(vertex), Some(color)],
        },
        primitive: wgpu::PrimitiveState {
            topology: if lines {
                wgpu::PrimitiveTopology::LineList
            } else {
                wgpu::PrimitiveTopology::TriangleList
            },
            ..Default::default()
        },
        depth_stencil: Some(wgpu::DepthStencilState {
            format: DEPTH,
            depth_write_enabled: Some(!blend),
            depth_compare: Some(wgpu::CompareFunction::Less),
            stencil: wgpu::StencilState::default(),
            bias: wgpu::DepthBiasState::default(),
        }),
        multisample: wgpu::MultisampleState {
            count: SAMPLES,
            ..Default::default()
        },
        fragment: Some(wgpu::FragmentState {
            module: shader,
            entry_point: Some("fragment"),
            compilation_options: wgpu::PipelineCompilationOptions::default(),
            targets: &[Some(wgpu::ColorTargetState {
                format: COLOR,
                blend: blend.then_some(wgpu::BlendState::ALPHA_BLENDING),
                write_mask: wgpu::ColorWrites::ALL,
            })],
        }),
        multiview_mask: None,
        cache: None,
    })
}

impl SceneRenderer {
    pub fn new(device: &wgpu::Device, queue: &wgpu::Queue) -> Self {
        let shader = device.create_shader_module(wgpu::include_wgsl!("scene.wgsl"));
        let uniform = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("scene uniform"),
            size: size_of::<Look>() as u64,
            usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });
        let group_layout = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("scene"),
            entries: &[wgpu::BindGroupLayoutEntry {
                binding: 0,
                visibility: wgpu::ShaderStages::VERTEX_FRAGMENT,
                ty: wgpu::BindingType::Buffer {
                    ty: wgpu::BufferBindingType::Uniform,
                    has_dynamic_offset: false,
                    min_binding_size: None,
                },
                count: None,
            }],
        });
        let layout = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
            label: Some("scene"),
            bind_group_layouts: &[Some(&group_layout)],
            ..Default::default()
        });
        let bind_group = device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("scene"),
            layout: &group_layout,
            entries: &[wgpu::BindGroupEntry {
                binding: 0,
                resource: uniform.as_entire_binding(),
            }],
        });
        Self {
            solid: pipeline(device, &shader, &layout, Layer::Body),
            blended: pipeline(device, &shader, &layout, Layer::Slice),
            lines: pipeline(device, &shader, &layout, Layer::Lines),
            device: device.clone(),
            queue: queue.clone(),
            uniform,
            bind_group,
            target: None,
            layers: [const { None }; 4],
        }
    }

    /// Replaces a layer. An empty mesh removes it. Buffers of the same size are reused.
    pub fn set(&mut self, layer: Layer, mesh: &Mesh) {
        let count = mesh.vertices.len() as u32;
        let slot = &mut self.layers[layer as usize];
        if count == 0 || mesh.colors.len() != mesh.vertices.len() {
            *slot = None;
            return;
        }
        if let Some(b) = slot.as_ref().filter(|b| b.count == count) {
            self.queue
                .write_buffer(&b.vertices, 0, cast_slice(&mesh.vertices));
            self.queue
                .write_buffer(&b.colors, 0, cast_slice(&mesh.colors));
            return;
        }
        let buffer = |contents: &[u8]| {
            self.device
                .create_buffer_init(&wgpu::util::BufferInitDescriptor {
                    label: Some("scene geometry"),
                    contents,
                    usage: wgpu::BufferUsages::VERTEX | wgpu::BufferUsages::COPY_DST,
                })
        };
        *slot = Some(Buffers {
            vertices: buffer(cast_slice(&mesh.vertices)),
            colors: buffer(cast_slice(&mesh.colors)),
            count,
        });
    }

    fn make_target(&self, size: [u32; 2]) -> Target {
        let texture = |format, samples, usage| {
            self.device
                .create_texture(&wgpu::TextureDescriptor {
                    label: Some("scene target"),
                    size: wgpu::Extent3d {
                        width: size[0],
                        height: size[1],
                        depth_or_array_layers: 1,
                    },
                    mip_level_count: 1,
                    sample_count: samples,
                    dimension: wgpu::TextureDimension::D2,
                    format,
                    usage: wgpu::TextureUsages::RENDER_ATTACHMENT | usage,
                    view_formats: &[],
                })
                .create_view(&wgpu::TextureViewDescriptor::default())
        };
        let none = wgpu::TextureUsages::empty();
        let shown = wgpu::TextureUsages::TEXTURE_BINDING | wgpu::TextureUsages::COPY_SRC;
        Target {
            size,
            color: texture(COLOR, SAMPLES, none),
            depth: texture(DEPTH, SAMPLES, none),
            output: texture(COLOR, 1, shown),
        }
    }

    /// Draws the scene. Returns the image and whether it is a new texture.
    pub fn render(&mut self, size: [u32; 2], look: &Look) -> (&wgpu::TextureView, bool) {
        let limit = self.device.limits().max_texture_dimension_2d;
        let size = size.map(|s| s.clamp(1, limit));
        let reusable = self.target.take().filter(|t| t.size == size);
        let recreated = reusable.is_none();
        let target = reusable.unwrap_or_else(|| self.make_target(size));
        self.queue
            .write_buffer(&self.uniform, 0, bytemuck::bytes_of(look));
        let mut encoder = self
            .device
            .create_command_encoder(&wgpu::CommandEncoderDescriptor::default());
        {
            let mut pass = encoder.begin_render_pass(&wgpu::RenderPassDescriptor {
                label: Some("scene"),
                color_attachments: &[Some(wgpu::RenderPassColorAttachment {
                    view: &target.color,
                    depth_slice: None,
                    resolve_target: Some(&target.output),
                    ops: wgpu::Operations {
                        load: wgpu::LoadOp::Clear(BACKGROUND),
                        store: wgpu::StoreOp::Discard,
                    },
                })],
                depth_stencil_attachment: Some(wgpu::RenderPassDepthStencilAttachment {
                    view: &target.depth,
                    depth_ops: Some(wgpu::Operations {
                        load: wgpu::LoadOp::Clear(1.0),
                        store: wgpu::StoreOp::Discard,
                    }),
                    stencil_ops: None,
                }),
                ..Default::default()
            });
            pass.set_bind_group(0, &self.bind_group, &[]);
            for layer in Layer::ALL {
                if let Some(b) = &self.layers[layer as usize] {
                    pass.set_pipeline(match layer {
                        Layer::Body | Layer::Interior => &self.solid,
                        Layer::Slice => &self.blended,
                        Layer::Lines => &self.lines,
                    });
                    pass.set_vertex_buffer(0, b.vertices.slice(..));
                    pass.set_vertex_buffer(1, b.colors.slice(..));
                    pass.draw(0..b.count, 0..1);
                }
            }
        }
        self.queue.submit([encoder.finish()]);
        (&self.target.insert(target).output, recreated)
    }
}

/// Light from above, ahead and to the right.
pub fn light(gloss: bool) -> Vec4 {
    Vec3::new(-0.45, 0.5, 0.75)
        .normalize()
        .extend(if gloss { 1.0 } else { 0.0 })
}
