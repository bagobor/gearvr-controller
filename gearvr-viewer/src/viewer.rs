//! The window and the drawing loop: everything the desktop app and the web page share.

use std::future::Future;
use std::pin::Pin;
use std::sync::Arc;

use gearvr_controller::sim::Simulator;
use gearvr_controller::Event;
use web_time::{Duration, Instant};
use winit::application::ApplicationHandler;
use winit::event::{ElementState, WindowEvent};
use winit::event_loop::{ActiveEventLoop, ControlFlow, EventLoopProxy};
use winit::keyboard::{Key, NamedKey};
use winit::window::{Window, WindowAttributes, WindowId};

use crate::gpu::{self, Renderer};
use crate::scene::{Frame, Scene, CAMERA};

/// What differs between the desktop app and the web page.
pub trait Platform {
    /// Whether Q and Esc close the viewer.
    const CAN_QUIT: bool;
    /// How the loop waits for the next frame while the picture can be seen.
    const BETWEEN_FRAMES: ControlFlow;

    /// Where the picture goes: a new window, or a canvas that is already on the page.
    fn window(&self, title: &str) -> Result<WindowAttributes, String>;
    /// Runs the graphics start-up. The desktop waits for it to finish; a browser cannot
    /// wait, so there it finishes later.
    fn start(&self, work: Pin<Box<dyn Future<Output = ()>>>);
    /// Feeds the scene everything that has happened since the last call.
    fn update(&mut self, scene: &mut Scene, now: f32);
    /// Shows the one-line status.
    fn show_title(&mut self, window: &Window, title: &str);
    /// Tells the user why the viewer is giving up, where nothing else will.
    fn failed(&mut self, _problem: &str) {}
}

/// A simulated controller that keeps pace with the clock.
pub struct Simulated {
    controller: Simulator,
    started: Instant,
    announced: bool,
}

impl Simulated {
    pub fn new() -> Simulated {
        Simulated {
            controller: Simulator::new(),
            started: Instant::now(),
            announced: false,
        }
    }

    /// Hands over everything the controller has sent since the last call.
    pub fn drain(&mut self, mut handle: impl FnMut(Event)) {
        if !self.announced {
            self.announced = true;
            handle(connected());
        }
        // After a long pause, such as a browser tab left in the background, carry on from
        // now instead of replaying the whole gap.
        let behind = self.started.elapsed().as_secs_f64() - self.controller.elapsed();
        if behind > 1.0 {
            self.started += Duration::from_secs_f64(behind);
        }
        while self.controller.elapsed() < self.started.elapsed().as_secs_f64() {
            handle(Event::Packet(self.controller.next_packet()));
        }
    }
}

/// What a simulated controller reports first.
pub fn connected() -> Event {
    Event::Connected {
        name: Simulator::NAME.into(),
        battery: None,
    }
}

/// The window and what draws into it.
pub struct Display {
    window: Arc<Window>,
    surface: wgpu::Surface<'static>,
    config: wgpu::SurfaceConfiguration,
    /// The format frames are drawn in: the surface's own, in its sRGB form.
    format: wgpu::TextureFormat,
    renderer: Renderer,
}

/// How the graphics start-up ended. It reaches the viewer as an event.
pub type Opened = Result<Display, String>;

impl Display {
    async fn open(
        window: Arc<Window>,
        instance: wgpu::Instance,
        surface: wgpu::Surface<'static>,
    ) -> Opened {
        let (adapter, device, queue) = gpu::open(&instance, Some(&surface)).await?;
        let size = window.inner_size();
        let mut config = surface
            .get_default_config(&adapter, size.width.max(1), size.height.max(1))
            .ok_or("The graphics device cannot draw to this window.")?;
        // Colours are worked out in linear light; an sRGB view has the GPU encode them for the screen.
        let format = config.format.add_srgb_suffix();
        if format != config.format {
            config.view_formats.push(format);
        }
        surface.configure(&device, &config);
        Ok(Display {
            window,
            surface,
            config,
            format,
            renderer: Renderer::new(device, queue, format),
        })
    }
}

pub struct Viewer<P: Platform> {
    platform: P,
    proxy: EventLoopProxy<Opened>,
    scene: Scene,
    frame: Frame,
    started: Instant,
    display: Option<Display>,
    /// True from the moment the window exists until the graphics start-up reports back.
    opening: bool,
    title: String,
    /// True while the window cannot be drawn to, for example when it is covered or minimized.
    hidden: bool,
    /// Why the viewer is giving up, if it is.
    problem: Option<String>,
}

impl<P: Platform> Viewer<P> {
    /// A viewer whose graphics start-up reports back through `proxy`.
    pub fn new(platform: P, proxy: EventLoopProxy<Opened>) -> Viewer<P> {
        Viewer {
            platform,
            proxy,
            scene: Scene::new(),
            frame: Frame::default(),
            started: Instant::now(),
            display: None,
            opening: false,
            title: String::new(),
            hidden: false,
            problem: None,
        }
    }

    /// Hands back the platform's side and, if the viewer gave up, why.
    #[cfg_attr(target_arch = "wasm32", allow(dead_code))]
    pub fn finish(self) -> (P, Option<String>) {
        (self.platform, self.problem)
    }

    fn give_up(&mut self, event_loop: &ActiveEventLoop, problem: String) {
        self.platform.failed(&problem);
        self.problem = Some(problem);
        event_loop.exit();
    }

    /// Makes the window and sets the graphics start-up going.
    fn open(&mut self, event_loop: &ActiveEventLoop) -> Result<(), String> {
        let attributes = self.platform.window(&self.scene.title())?;
        let window = Arc::new(
            event_loop
                .create_window(attributes)
                .map_err(|error| format!("Could not open a window: {error}"))?,
        );
        let instance = wgpu::Instance::new(wgpu::InstanceDescriptor::new_with_display_handle(
            Box::new(event_loop.owned_display_handle()),
        ));
        let surface = instance
            .create_surface(window.clone())
            .map_err(|error| format!("Could not draw to the window: {error}"))?;
        let proxy = self.proxy.clone();
        self.platform.start(Box::pin(async move {
            let opened = Display::open(window, instance, surface).await;
            // If the loop has already ended there is nobody left to tell.
            let _ = proxy.send_event(opened);
        }));
        Ok(())
    }

    fn redraw(&mut self, event_loop: &ActiveEventLoop) {
        let Some(display) = &mut self.display else {
            return;
        };
        let (width, height) = (display.config.width, display.config.height);
        let aspect = width as f32 / height as f32;
        let now = self.started.elapsed().as_secs_f32();
        self.scene.build(now, aspect, &mut self.frame);

        let (texture, stale) = match display.surface.get_current_texture() {
            wgpu::CurrentSurfaceTexture::Success(texture) => (texture, false),
            wgpu::CurrentSurfaceTexture::Suboptimal(texture) => (texture, true),
            wgpu::CurrentSurfaceTexture::Outdated | wgpu::CurrentSurfaceTexture::Lost => {
                display
                    .surface
                    .configure(display.renderer.device(), &display.config);
                return;
            }
            wgpu::CurrentSurfaceTexture::Timeout | wgpu::CurrentSurfaceTexture::Occluded => {
                self.hidden = true;
                return;
            }
            wgpu::CurrentSurfaceTexture::Validation => {
                self.give_up(
                    event_loop,
                    "The graphics device rejected the window's surface.".into(),
                );
                return;
            }
        };
        self.hidden = false;
        let view = texture.texture.create_view(&wgpu::TextureViewDescriptor {
            format: Some(display.format),
            ..Default::default()
        });
        display.renderer.draw(
            &view,
            width,
            height,
            &CAMERA.view_projection(aspect),
            &self.frame,
        );
        display.window.pre_present_notify();
        display.renderer.present(texture);
        if stale {
            display
                .surface
                .configure(display.renderer.device(), &display.config);
        }
    }
}

impl<P: Platform> ApplicationHandler<Opened> for Viewer<P> {
    fn resumed(&mut self, event_loop: &ActiveEventLoop) {
        if self.display.is_some() || self.opening {
            return;
        }
        match self.open(event_loop) {
            Ok(()) => self.opening = true,
            Err(problem) => self.give_up(event_loop, problem),
        }
    }

    fn user_event(&mut self, event_loop: &ActiveEventLoop, opened: Opened) {
        self.opening = false;
        match opened {
            Ok(display) => {
                display.window.request_redraw();
                self.display = Some(display);
            }
            Err(problem) => self.give_up(event_loop, problem),
        }
    }

    fn window_event(&mut self, event_loop: &ActiveEventLoop, _: WindowId, event: WindowEvent) {
        match event {
            WindowEvent::CloseRequested => event_loop.exit(),
            WindowEvent::Resized(size) => {
                if let Some(display) = &mut self.display {
                    if size.width > 0 && size.height > 0 {
                        display.config.width = size.width;
                        display.config.height = size.height;
                        display
                            .surface
                            .configure(display.renderer.device(), &display.config);
                        display.window.request_redraw();
                    }
                }
            }
            WindowEvent::KeyboardInput { event, .. }
                if event.state == ElementState::Pressed && !event.repeat =>
            {
                match event.logical_key.as_ref() {
                    Key::Named(NamedKey::Escape) if P::CAN_QUIT => event_loop.exit(),
                    Key::Character(key) => match key.to_lowercase().as_str() {
                        "q" if P::CAN_QUIT => event_loop.exit(),
                        "r" => self.scene.recenter(),
                        "c" => self.scene.clear(),
                        "m" => self.scene.toggle_magnetometer(),
                        _ => {}
                    },
                    _ => {}
                }
            }
            WindowEvent::RedrawRequested => self.redraw(event_loop),
            _ => {}
        }
    }

    fn about_to_wait(&mut self, event_loop: &ActiveEventLoop) {
        // Keep up with the controller even while the window is out of sight.
        let now = self.started.elapsed().as_secs_f32();
        self.platform.update(&mut self.scene, now);

        let Some(display) = &self.display else {
            return;
        };
        let title = self.scene.title();
        if title != self.title {
            self.platform.show_title(&display.window, &title);
            self.title = title;
        }
        // Drawing waits for the screen, which paces the loop. With nothing to draw to,
        // check back ten times a second instead of spinning.
        event_loop.set_control_flow(if self.hidden {
            ControlFlow::WaitUntil(Instant::now() + Duration::from_millis(100))
        } else {
            P::BETWEEN_FRAMES
        });
        display.window.request_redraw();
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_simulated_controller_announces_itself_first() {
        let mut simulated = Simulated::new();
        let mut events = Vec::new();
        simulated.drain(|event| events.push(event));
        assert!(matches!(events.first(), Some(Event::Connected { .. })));
    }

    #[test]
    fn a_simulated_controller_does_not_replay_a_long_pause() {
        let mut simulated = Simulated::new();
        simulated.started -= Duration::from_secs(600);
        let mut packets = 0;
        simulated.drain(|event| packets += usize::from(matches!(event, Event::Packet(_))));
        // Ten minutes of packets would be tens of thousands.
        assert!(packets < 100, "{packets} packets after the pause");

        // From there it carries on at the usual pace.
        std::thread::sleep(Duration::from_millis(120));
        let mut after = 0;
        simulated.drain(|event| after += usize::from(matches!(event, Event::Packet(_))));
        assert!((1..100).contains(&after), "{after} packets in 120 ms");
    }
}
