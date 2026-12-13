//! Runs the 3D view without a window and reads back what a user would see.

#![allow(dead_code)]

use std::sync::{Arc, OnceLock};

use datum_view::viewport::{Look, Viewport, ViewportOutput};
use egui_wgpu::wgpu;

/// The first device that opens, with the limits egui asks for: a graphics card before a
/// software driver, Vulkan before GL.
async fn open_device() -> Result<egui_wgpu::WgpuSetupExisting, String> {
    let setup = egui_wgpu::WgpuSetupCreateNew::without_display_handle();
    let backends = setup.instance_descriptor.backends;
    let limits = setup.device_descriptor.clone();
    let instance = egui_wgpu::WgpuSetup::from(setup).new_instance().await;
    let mut adapters = instance.enumerate_adapters(backends).await;
    adapters.sort_by_key(|a| {
        let info = a.get_info();
        (
            info.device_type == wgpu::DeviceType::Cpu,
            info.backend == wgpu::Backend::Gl,
        )
    });
    let mut refused = Vec::new();
    for adapter in adapters {
        match adapter.request_device(&limits(&adapter)).await {
            Ok((device, queue)) => {
                return Ok(egui_wgpu::WgpuSetupExisting {
                    instance,
                    adapter,
                    device,
                    queue,
                })
            }
            Err(e) => refused.push(format!("{}: {e}", adapter.get_info().name)),
        }
    }
    Err(format!(
        "no graphics device to draw with ({}). Without a GPU, install Mesa's software driver \
         (package mesa-vulkan-drivers, which has lavapipe).",
        if refused.is_empty() {
            "none found".into()
        } else {
            refused.join("; ")
        }
    ))
}

pub struct Headless {
    pub state: egui_wgpu::RenderState,
    ctx: egui::Context,
    pub size: [u32; 2],
    pub pixels_per_point: f32,
    time: f64,
    /// Whether the last frame asked for another one.
    pub wants_repaint: bool,
}

pub struct Picture {
    pub size: [u32; 2],
    pub rgba: Vec<u8>,
}

impl Picture {
    pub fn at(&self, x: u32, y: u32) -> [u8; 3] {
        let i = 4 * (y * self.size[0] + x) as usize;
        [self.rgba[i], self.rgba[i + 1], self.rgba[i + 2]]
    }

    pub fn save(&self, path: &std::path::Path) -> Result<(), Box<dyn std::error::Error>> {
        let file = std::io::BufWriter::new(std::fs::File::create(path)?);
        let mut png = png::Encoder::new(file, self.size[0], self.size[1]);
        png.set_color(png::ColorType::Rgba);
        png.set_depth(png::BitDepth::Eight);
        png.write_header()?.write_image_data(&self.rgba)?;
        Ok(())
    }
}

impl Headless {
    /// `WGPU_BACKEND=gl` draws with the limits of WebGL2.
    pub fn new(size: [u32; 2], pixels_per_point: f32, dark: bool) -> Result<Headless, String> {
        // One device for all: drivers have been seen to hang when several threads open and
        // close their own.
        static DEVICE: OnceLock<Result<egui_wgpu::WgpuSetupExisting, String>> = OnceLock::new();
        let device = DEVICE
            .get_or_init(|| pollster::block_on(open_device()))
            .clone()?;
        // Put together by hand: `RenderState::create` looks for adapters again, which EGL
        // refuses to do from two threads at once.
        let target_format = wgpu::TextureFormat::Rgba8Unorm;
        let renderer = egui_wgpu::Renderer::new(&device.device, target_format, Default::default());
        let state = egui_wgpu::RenderState {
            adapter: device.adapter,
            available_adapters: Vec::new(),
            instance: device.instance,
            device: device.device,
            queue: device.queue,
            target_format,
            renderer: Arc::new(egui::mutex::RwLock::new(renderer)),
        };
        let ctx = egui::Context::default();
        ctx.set_visuals(if dark {
            egui::Visuals::dark()
        } else {
            egui::Visuals::light()
        });
        Ok(Headless {
            state,
            ctx,
            size,
            pixels_per_point,
            time: 0.0,
            wants_repaint: false,
        })
    }

    /// One frame with these input events, `seconds` after the last one.
    pub fn frame(
        &mut self,
        view: &mut Viewport,
        look: &Look,
        seconds: f64,
        events: Vec<egui::Event>,
    ) -> (ViewportOutput, Picture) {
        let (out, full) = self.run(view, look, seconds, events);
        (out, self.paint(full))
    }

    fn run(
        &mut self,
        view: &mut Viewport,
        look: &Look,
        seconds: f64,
        events: Vec<egui::Event>,
    ) -> (ViewportOutput, egui::FullOutput) {
        self.time += seconds;
        let ppp = self.pixels_per_point;
        let mut input = egui::RawInput {
            screen_rect: Some(egui::Rect::from_min_size(
                egui::Pos2::ZERO,
                egui::vec2(self.size[0] as f32, self.size[1] as f32) / ppp,
            )),
            time: Some(self.time),
            events,
            ..Default::default()
        };
        input
            .viewports
            .entry(egui::ViewportId::ROOT)
            .or_default()
            .native_pixels_per_point = Some(ppp);
        let mut out = ViewportOutput::default();
        let full = self.ctx.run_ui(input, |ui| out = view.ui(ui, look));
        self.wants_repaint = full
            .viewport_output
            .values()
            .any(|v| v.repaint_delay.is_zero());
        (out, full)
    }

    /// Like [`Self::frame`], but how long it took instead of the picture: the widget's own
    /// work and the drawing it submitted, until the device is done.
    pub fn time(
        &mut self,
        view: &mut Viewport,
        look: &Look,
        events: Vec<egui::Event>,
    ) -> (ViewportOutput, std::time::Duration) {
        let start = std::time::Instant::now();
        let (out, mut full) = self.run(view, look, 0.016, events);
        self.state
            .device
            .poll(wgpu::PollType::wait_indefinitely())
            .expect("the device finishes the picture");
        let spent = start.elapsed();
        full.textures_delta.clear();
        (out, spent)
    }

    /// Frames until the view stands still.
    pub fn settle(&mut self, view: &mut Viewport, look: &Look) -> Picture {
        let mut picture = self.frame(view, look, 0.016, vec![]).1;
        for _ in 0..100 {
            if !self.wants_repaint {
                break;
            }
            picture = self.frame(view, look, 0.1, vec![]).1;
        }
        picture
    }

    fn paint(&self, mut full: egui::FullOutput) -> Picture {
        let (device, queue) = (&self.state.device, &self.state.queue);
        let jobs = self.ctx.tessellate(full.shapes, full.pixels_per_point);
        let [width, height] = self.size;
        let extent = wgpu::Extent3d {
            width,
            height,
            depth_or_array_layers: 1,
        };
        let target = device.create_texture(&wgpu::TextureDescriptor {
            label: Some("window"),
            size: extent,
            mip_level_count: 1,
            sample_count: 1,
            dimension: wgpu::TextureDimension::D2,
            format: self.state.target_format,
            usage: wgpu::TextureUsages::RENDER_ATTACHMENT | wgpu::TextureUsages::COPY_SRC,
            view_formats: &[],
        });
        let screen = egui_wgpu::ScreenDescriptor {
            size_in_pixels: self.size,
            pixels_per_point: full.pixels_per_point,
        };
        let mut renderer = self.state.renderer.write();
        for (id, deltas) in &full.textures_delta.set {
            for delta in deltas {
                renderer.update_texture(device, queue, *id, delta);
            }
        }
        let mut encoder = device.create_command_encoder(&Default::default());
        renderer.update_buffers(device, queue, &mut encoder, &jobs, &screen);
        {
            let mut pass = encoder
                .begin_render_pass(&wgpu::RenderPassDescriptor {
                    label: Some("window"),
                    color_attachments: &[Some(wgpu::RenderPassColorAttachment {
                        view: &target.create_view(&Default::default()),
                        depth_slice: None,
                        resolve_target: None,
                        ops: Default::default(),
                    })],
                    ..Default::default()
                })
                .forget_lifetime();
            renderer.render(&mut pass, &jobs, &screen);
        }
        let row = (4 * width).next_multiple_of(wgpu::COPY_BYTES_PER_ROW_ALIGNMENT);
        let buffer = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("read back"),
            size: u64::from(row) * u64::from(height),
            usage: wgpu::BufferUsages::MAP_READ | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });
        encoder.copy_texture_to_buffer(
            target.as_image_copy(),
            wgpu::TexelCopyBufferInfo {
                buffer: &buffer,
                layout: wgpu::TexelCopyBufferLayout {
                    offset: 0,
                    bytes_per_row: Some(row),
                    rows_per_image: None,
                },
            },
            extent,
        );
        queue.submit([encoder.finish()]);
        for id in &full.textures_delta.free {
            renderer.free_texture(id);
        }
        full.textures_delta.clear();
        buffer.slice(..).map_async(wgpu::MapMode::Read, |r| {
            r.expect("the picture can be read back");
        });
        device
            .poll(wgpu::PollType::wait_indefinitely())
            .expect("the device finishes the picture");
        let data = buffer
            .slice(..)
            .get_mapped_range()
            .expect("the picture is mapped");
        let rgba = data
            .chunks(row as usize)
            .flat_map(|r| &r[..4 * width as usize])
            .copied()
            .collect();
        Picture {
            size: self.size,
            rgba,
        }
    }
}
