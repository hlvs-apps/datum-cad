//! A graphics device without a window, and pictures read back from it.
//!
//! wgpu's own variables choose another device: `WGPU_BACKEND` (`vulkan`, `gl`, …) and
//! `WGPU_ADAPTER_NAME` (a part of its name, `llvmpipe` for Mesa's software driver).

use std::sync::{mpsc, OnceLock};
use std::time::Duration;

/// An open graphics device and where it comes from.
#[derive(Clone, Debug)]
pub struct Device {
    pub instance: wgpu::Instance,
    pub adapter: wgpu::Adapter,
    pub device: wgpu::Device,
    pub queue: wgpu::Queue,
}

/// Pictures up to this size, pixels.
const LARGEST: u32 = 8192;

/// The one device of this process, opened by whoever asks first: drivers have been seen to hang
/// when several threads open and close their own. The error is for the user.
pub fn device() -> Result<&'static Device, String> {
    static DEVICE: OnceLock<Result<Device, String>> = OnceLock::new();
    let opened = DEVICE.get_or_init(|| pollster::block_on(open()));
    opened.as_ref().map_err(Clone::clone)
}

/// A graphics card before a software driver. GL only where there is nothing else.
async fn open() -> Result<Device, String> {
    let asked = wgpu::Backends::from_env();
    let instance = wgpu::Instance::new(wgpu::InstanceDescriptor {
        backends: asked.unwrap_or(wgpu::Backends::PRIMARY | wgpu::Backends::GL),
        flags: wgpu::InstanceFlags::from_build_config().with_env(),
        backend_options: wgpu::BackendOptions::from_env_or_default(),
        memory_budget_thresholds: wgpu::MemoryBudgetThresholds::default(),
        display: None,
    });
    let name = std::env::var("WGPU_ADAPTER_NAME").map(|n| n.to_lowercase());
    let mut refused = Vec::new();
    let turns = match asked {
        Some(backends) => vec![backends],
        None => vec![wgpu::Backends::PRIMARY, wgpu::Backends::GL],
    };
    for backends in turns {
        let mut adapters = instance.enumerate_adapters(backends).await;
        if let Ok(name) = &name {
            adapters.retain(|a| a.get_info().name.to_lowercase().contains(name));
        }
        adapters.sort_by_key(|a| a.get_info().device_type == wgpu::DeviceType::Cpu);
        for adapter in adapters {
            match request(&adapter).await {
                Ok((device, queue)) => {
                    return Ok(Device {
                        instance,
                        adapter,
                        device,
                        queue,
                    })
                }
                Err(e) => refused.push(format!("{}: {e}", adapter.get_info().name)),
            }
        }
    }
    let found = match refused.is_empty() {
        true => "none was found".into(),
        false => refused.join("; "),
    };
    Err(format!(
        "no graphics device to draw with ({found}). Without a graphics card Mesa's software driver \
         draws: install the package mesa-vulkan-drivers (Debian, Ubuntu: `sudo apt install \
         mesa-vulkan-drivers`)"
    ))
}

async fn request(
    adapter: &wgpu::Adapter,
) -> Result<(wgpu::Device, wgpu::Queue), wgpu::RequestDeviceError> {
    let there = adapter.limits();
    let base = match adapter.get_info().backend {
        // What a browser without WebGPU has.
        wgpu::Backend::Gl => wgpu::Limits::downlevel_webgl2_defaults(),
        _ => wgpu::Limits::default(),
    };
    let descriptor = wgpu::DeviceDescriptor {
        label: Some("datum"),
        required_limits: wgpu::Limits {
            max_texture_dimension_2d: LARGEST.min(there.max_texture_dimension_2d),
            max_buffer_size: there.max_buffer_size,
            ..base
        },
        ..Default::default()
    };
    adapter.request_device(&descriptor).await
}

/// Do `work` on the device. What the device finds wrong with it, now or when it runs out of
/// memory, is the error.
pub fn checked<T>(device: &wgpu::Device, work: impl FnOnce() -> T) -> Result<T, String> {
    use wgpu::ErrorFilter::{Internal, OutOfMemory, Validation};
    let scopes = [Internal, Validation, OutOfMemory].map(|kind| device.push_error_scope(kind));
    let done = work();
    // The last one that was opened is closed first.
    let errors = (scopes.into_iter().rev()).map(|scope| pollster::block_on(scope.pop()));
    match errors.collect::<Vec<_>>().into_iter().flatten().next() {
        Some(wgpu::Error::OutOfMemory { .. }) => {
            Err("the graphics device has not enough memory for this picture".into())
        }
        Some(e) => Err(format!("the graphics device refused the picture: {e}")),
        None => Ok(done),
    }
}

/// The pixels of a texture with four bytes each, row by row from the top.
pub fn read_back(
    device: &wgpu::Device,
    queue: &wgpu::Queue,
    texture: &wgpu::Texture,
) -> Result<Vec<[u8; 4]>, String> {
    let (width, height) = (texture.width(), texture.height());
    let row = (4 * width).next_multiple_of(wgpu::COPY_BYTES_PER_ROW_ALIGNMENT);
    let failed = |what: String| format!("the picture could not be read back: {what}");
    let buffer = checked(device, || {
        let buffer = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("read back"),
            size: u64::from(row) * u64::from(height),
            usage: wgpu::BufferUsages::MAP_READ | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });
        let mut encoder = device.create_command_encoder(&Default::default());
        encoder.copy_texture_to_buffer(
            texture.as_image_copy(),
            wgpu::TexelCopyBufferInfo {
                buffer: &buffer,
                layout: wgpu::TexelCopyBufferLayout {
                    offset: 0,
                    bytes_per_row: Some(row),
                    rows_per_image: None,
                },
            },
            texture.size(),
        );
        queue.submit([encoder.finish()]);
        buffer
    })?;
    let (told, answer) = mpsc::channel();
    buffer.map_async(wgpu::MapMode::Read, .., move |result| {
        let _ = told.send(result);
    });
    device
        .poll(wgpu::PollType::wait_indefinitely())
        .map_err(|e| failed(e.to_string()))?;
    // The poll of another thread may have taken the signal; it comes a moment later then.
    match answer.recv_timeout(Duration::from_secs(60)) {
        Ok(Ok(())) => {}
        Ok(Err(e)) => return Err(failed(e.to_string())),
        Err(_) => return Err(failed("the device did not finish it".into())),
    }
    let data = (buffer.get_mapped_range(..)).map_err(|e| failed(e.to_string()))?;
    let rows = data.chunks(row as usize);
    let pixels = rows.flat_map(|r| r[..4 * width as usize].as_chunks().0);
    Ok(pixels.copied().collect())
}

#[cfg(test)]
mod tests {
    use super::*;

    // Value: protects=a picture is read back also when another thread's poll takes its signal;
    // seam=threads that share the one device; no_claim=what the picture shows.
    #[test]
    fn threads_that_share_the_device_all_get_their_pictures() {
        let Device { device, queue, .. } = device().unwrap();
        std::thread::scope(|s| {
            for shade in 1..=16u8 {
                s.spawn(move || {
                    let texture = device.create_texture(&wgpu::TextureDescriptor {
                        label: None,
                        size: wgpu::Extent3d {
                            width: 5,
                            height: 3,
                            depth_or_array_layers: 1,
                        },
                        mip_level_count: 1,
                        sample_count: 1,
                        dimension: wgpu::TextureDimension::D2,
                        format: wgpu::TextureFormat::Rgba8Unorm,
                        usage: wgpu::TextureUsages::COPY_SRC | wgpu::TextureUsages::COPY_DST,
                        view_formats: &[],
                    });
                    let layout = wgpu::TexelCopyBufferLayout {
                        offset: 0,
                        bytes_per_row: Some(20),
                        rows_per_image: None,
                    };
                    queue.write_texture(
                        texture.as_image_copy(),
                        &[shade; 60],
                        layout,
                        texture.size(),
                    );
                    for _ in 0..200 {
                        let pixels = read_back(device, queue, &texture).unwrap();
                        assert_eq!(pixels, [[shade; 4]; 15]);
                    }
                });
            }
        });
    }
}
