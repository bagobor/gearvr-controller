//! Drawing with wgpu. The same renderer serves the window, the web page's canvas and the
//! off-screen picture.

#[cfg(not(target_arch = "wasm32"))]
use std::sync::mpsc;

use crate::mesh::{rgb, Mat4, Mesh};
use crate::scene::{Frame, BACKGROUND};

/// Samples per pixel, for smooth edges.
const SAMPLES: u32 = 4;
const DEPTH_FORMAT: wgpu::TextureFormat = wgpu::TextureFormat::Depth32Float;
/// The format of off-screen pictures: 8-bit red, green, blue, alpha in the sRGB encoding PNG uses.
#[cfg(not(target_arch = "wasm32"))]
pub const PICTURE_FORMAT: wgpu::TextureFormat = wgpu::TextureFormat::Rgba8UnormSrgb;
/// Direction toward the light: from above, behind the viewer and a little to the left.
const LIGHT: [f32; 4] = [-0.348, -0.497, 0.795, 0.0];
/// Bytes in the block of values shared by every vertex: a 4×4 matrix and the light.
const GLOBALS_SIZE: u64 = 80;

/// Finds a GPU and opens it. Pass the window's surface so the choice can draw to it.
pub async fn open(
    instance: &wgpu::Instance,
    surface: Option<&wgpu::Surface<'_>>,
) -> Result<(wgpu::Adapter, wgpu::Device, wgpu::Queue), String> {
    let adapter = instance
        .request_adapter(&wgpu::RequestAdapterOptions {
            compatible_surface: surface,
            ..Default::default()
        })
        .await
        .map_err(|error| format!("No usable graphics device: {error}"))?;
    let (device, queue) = adapter
        .request_device(&wgpu::DeviceDescriptor {
            label: Some("gearvr-viewer"),
            ..Default::default()
        })
        .await
        .map_err(|error| format!("Could not open the graphics device: {error}"))?;
    Ok((adapter, device, queue))
}

/// The multisampled colour and depth images a frame is drawn into before it is resolved.
struct Targets {
    width: u32,
    height: u32,
    color: wgpu::TextureView,
    depth: wgpu::TextureView,
}

pub struct Renderer {
    device: wgpu::Device,
    queue: wgpu::Queue,
    format: wgpu::TextureFormat,
    /// Draws in order, each triangle over the last.
    backdrop: wgpu::RenderPipeline,
    /// Draws with depth, so nearer surfaces hide farther ones.
    solid: wgpu::RenderPipeline,
    globals: wgpu::Buffer,
    bind_group: wgpu::BindGroup,
    vertices: wgpu::Buffer,
    targets: Option<Targets>,
    bytes: Vec<u8>,
}

impl Renderer {
    /// A renderer that draws into images of the given format.
    pub fn new(device: wgpu::Device, queue: wgpu::Queue, format: wgpu::TextureFormat) -> Renderer {
        let shader = device.create_shader_module(wgpu::ShaderModuleDescriptor {
            label: Some("shader"),
            source: wgpu::ShaderSource::Wgsl(include_str!("shader.wgsl").into()),
        });
        let layout = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("globals"),
            entries: &[wgpu::BindGroupLayoutEntry {
                binding: 0,
                visibility: wgpu::ShaderStages::VERTEX,
                ty: wgpu::BindingType::Buffer {
                    ty: wgpu::BufferBindingType::Uniform,
                    has_dynamic_offset: false,
                    min_binding_size: None,
                },
                count: None,
            }],
        });
        let globals = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("globals"),
            size: GLOBALS_SIZE,
            usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });
        let bind_group = device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("globals"),
            layout: &layout,
            entries: &[wgpu::BindGroupEntry {
                binding: 0,
                resource: globals.as_entire_binding(),
            }],
        });
        let pipeline_layout = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
            label: Some("pipeline"),
            bind_group_layouts: &[Some(&layout)],
            immediate_size: 0,
        });
        let attributes = wgpu::vertex_attr_array![
            0 => Float32x3,
            1 => Float32x3,
            2 => Float32x4,
            3 => Float32,
        ];
        let pipeline = |label: &str, depth_write: bool, depth_compare: wgpu::CompareFunction| {
            device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
                label: Some(label),
                layout: Some(&pipeline_layout),
                vertex: wgpu::VertexState {
                    module: &shader,
                    entry_point: Some("vertex"),
                    compilation_options: Default::default(),
                    buffers: &[Some(wgpu::VertexBufferLayout {
                        array_stride: (Mesh::FLOATS * 4) as u64,
                        step_mode: wgpu::VertexStepMode::Vertex,
                        attributes: &attributes,
                    })],
                },
                primitive: wgpu::PrimitiveState {
                    // Ribbons and discs are seen from either side.
                    cull_mode: None,
                    ..Default::default()
                },
                depth_stencil: Some(wgpu::DepthStencilState {
                    format: DEPTH_FORMAT,
                    depth_write_enabled: Some(depth_write),
                    depth_compare: Some(depth_compare),
                    stencil: Default::default(),
                    bias: Default::default(),
                }),
                multisample: wgpu::MultisampleState {
                    count: SAMPLES,
                    ..Default::default()
                },
                fragment: Some(wgpu::FragmentState {
                    module: &shader,
                    entry_point: Some("fragment"),
                    compilation_options: Default::default(),
                    targets: &[Some(wgpu::ColorTargetState {
                        format,
                        blend: Some(wgpu::BlendState::ALPHA_BLENDING),
                        write_mask: wgpu::ColorWrites::ALL,
                    })],
                }),
                multiview_mask: None,
                cache: None,
            })
        };
        let backdrop = pipeline("backdrop", false, wgpu::CompareFunction::Always);
        let solid = pipeline("solid", true, wgpu::CompareFunction::LessEqual);
        let vertices = vertex_buffer(&device, 1 << 20);
        Renderer {
            device,
            queue,
            format,
            backdrop,
            solid,
            globals,
            bind_group,
            vertices,
            targets: None,
            bytes: Vec::new(),
        }
    }

    pub fn device(&self) -> &wgpu::Device {
        &self.device
    }

    /// Shows a finished frame in its window.
    pub fn present(&self, texture: wgpu::SurfaceTexture) {
        self.queue.present(texture);
    }

    /// Draws `frame` into `target`, an image `width` by `height` pixels in this renderer's format.
    pub fn draw(
        &mut self,
        target: &wgpu::TextureView,
        width: u32,
        height: u32,
        view_projection: &Mat4,
        frame: &Frame,
    ) {
        self.bytes.clear();
        for value in view_projection.iter().chain(&LIGHT) {
            self.bytes.extend_from_slice(&value.to_le_bytes());
        }
        self.queue.write_buffer(&self.globals, 0, &self.bytes);

        self.bytes.clear();
        self.bytes.reserve(frame.mesh.data.len() * 4);
        for value in &frame.mesh.data {
            self.bytes.extend_from_slice(&value.to_le_bytes());
        }
        let size = self.bytes.len() as u64;
        if size > self.vertices.size() {
            self.vertices = vertex_buffer(&self.device, size.next_power_of_two());
        }
        self.queue.write_buffer(&self.vertices, 0, &self.bytes);

        if !self
            .targets
            .as_ref()
            .is_some_and(|t| t.width == width && t.height == height)
        {
            self.targets = Some(self.create_targets(width, height));
        }
        let Some(targets) = &self.targets else {
            return;
        };

        let [r, g, b] = rgb(BACKGROUND).map(f64::from);
        let mut encoder = self
            .device
            .create_command_encoder(&wgpu::CommandEncoderDescriptor {
                label: Some("frame"),
            });
        {
            let mut pass = encoder.begin_render_pass(&wgpu::RenderPassDescriptor {
                label: Some("frame"),
                color_attachments: &[Some(wgpu::RenderPassColorAttachment {
                    view: &targets.color,
                    depth_slice: None,
                    resolve_target: Some(target),
                    ops: wgpu::Operations {
                        load: wgpu::LoadOp::Clear(wgpu::Color { r, g, b, a: 1.0 }),
                        // Only the resolved image is kept.
                        store: wgpu::StoreOp::Discard,
                    },
                })],
                depth_stencil_attachment: Some(wgpu::RenderPassDepthStencilAttachment {
                    view: &targets.depth,
                    depth_ops: Some(wgpu::Operations {
                        load: wgpu::LoadOp::Clear(1.0),
                        store: wgpu::StoreOp::Discard,
                    }),
                    stencil_ops: None,
                }),
                timestamp_writes: None,
                occlusion_query_set: None,
                multiview_mask: None,
            });
            let count = frame.mesh.vertex_count() as u32;
            let backdrop = (frame.backdrop as u32).min(count);
            pass.set_bind_group(0, &self.bind_group, &[]);
            pass.set_vertex_buffer(0, self.vertices.slice(..size));
            pass.set_pipeline(&self.backdrop);
            pass.draw(0..backdrop, 0..1);
            pass.set_pipeline(&self.solid);
            pass.draw(backdrop..count, 0..1);
        }
        self.queue.submit([encoder.finish()]);
    }

    /// Draws `frame` off screen and returns its pixels: rows from the top, four bytes
    /// (red, green, blue, alpha) per pixel. The renderer must be made for [`PICTURE_FORMAT`].
    #[cfg(not(target_arch = "wasm32"))]
    pub fn capture(
        &mut self,
        width: u32,
        height: u32,
        view_projection: &Mat4,
        frame: &Frame,
    ) -> Result<Vec<u8>, String> {
        assert_eq!(self.format, PICTURE_FORMAT);
        let extent = wgpu::Extent3d {
            width,
            height,
            depth_or_array_layers: 1,
        };
        let picture = self.device.create_texture(&wgpu::TextureDescriptor {
            label: Some("picture"),
            size: extent,
            mip_level_count: 1,
            sample_count: 1,
            dimension: wgpu::TextureDimension::D2,
            format: PICTURE_FORMAT,
            usage: wgpu::TextureUsages::RENDER_ATTACHMENT | wgpu::TextureUsages::COPY_SRC,
            view_formats: &[],
        });
        let view = picture.create_view(&Default::default());
        self.draw(&view, width, height, view_projection, frame);

        // Rows in the copy must be a multiple of 256 bytes long; the padding is dropped below.
        let row = width as usize * 4;
        let padded = row.next_multiple_of(wgpu::COPY_BYTES_PER_ROW_ALIGNMENT as usize);
        let buffer = self.device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("picture"),
            size: (padded * height as usize) as u64,
            usage: wgpu::BufferUsages::COPY_DST | wgpu::BufferUsages::MAP_READ,
            mapped_at_creation: false,
        });
        let mut encoder = self
            .device
            .create_command_encoder(&wgpu::CommandEncoderDescriptor {
                label: Some("read back"),
            });
        encoder.copy_texture_to_buffer(
            wgpu::TexelCopyTextureInfo {
                texture: &picture,
                mip_level: 0,
                origin: wgpu::Origin3d::ZERO,
                aspect: wgpu::TextureAspect::All,
            },
            wgpu::TexelCopyBufferInfo {
                buffer: &buffer,
                layout: wgpu::TexelCopyBufferLayout {
                    offset: 0,
                    bytes_per_row: Some(padded as u32),
                    rows_per_image: Some(height),
                },
            },
            extent,
        );
        self.queue.submit([encoder.finish()]);

        let (sender, receiver) = mpsc::channel();
        buffer
            .slice(..)
            .map_async(wgpu::MapMode::Read, move |result| {
                let _ = sender.send(result);
            });
        self.device
            .poll(wgpu::PollType::wait_indefinitely())
            .map_err(|error| format!("The graphics device stopped responding: {error}"))?;
        receiver
            .recv()
            .map_err(|_| "The picture never came back from the graphics device.".to_string())?
            .map_err(|error| format!("Could not read the picture back: {error}"))?;
        let mapped = buffer
            .slice(..)
            .get_mapped_range()
            .map_err(|error| format!("Could not read the picture back: {error}"))?;
        let mut pixels = Vec::with_capacity(row * height as usize);
        for line in mapped.chunks_exact(padded) {
            pixels.extend_from_slice(&line[..row]);
        }
        Ok(pixels)
    }

    fn create_targets(&self, width: u32, height: u32) -> Targets {
        let image = |label: &str, format: wgpu::TextureFormat| {
            self.device
                .create_texture(&wgpu::TextureDescriptor {
                    label: Some(label),
                    size: wgpu::Extent3d {
                        width,
                        height,
                        depth_or_array_layers: 1,
                    },
                    mip_level_count: 1,
                    sample_count: SAMPLES,
                    dimension: wgpu::TextureDimension::D2,
                    format,
                    usage: wgpu::TextureUsages::RENDER_ATTACHMENT,
                    view_formats: &[],
                })
                .create_view(&Default::default())
        };
        Targets {
            width,
            height,
            color: image("colour", self.format),
            depth: image("depth", DEPTH_FORMAT),
        }
    }
}

fn vertex_buffer(device: &wgpu::Device, size: u64) -> wgpu::Buffer {
    device.create_buffer(&wgpu::BufferDescriptor {
        label: Some("vertices"),
        size,
        usage: wgpu::BufferUsages::VERTEX | wgpu::BufferUsages::COPY_DST,
        mapped_at_creation: false,
    })
}
