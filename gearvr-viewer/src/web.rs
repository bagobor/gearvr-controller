//! The web page's side: draws into the page's canvas and takes the controller's data from
//! the page's JavaScript, which is what talks to Web Bluetooth.
//!
//! The page starts with the simulated controller. When the page reports a real one, that
//! takes over; `simulate` switches back.

use std::cell::RefCell;
use std::collections::VecDeque;
use std::future::Future;
use std::pin::Pin;

use gearvr_controller::{Event, Packet};
use wasm_bindgen::prelude::*;
use web_sys::{Element, HtmlCanvasElement};
use winit::event_loop::{ControlFlow, EventLoop};
use winit::platform::web::{EventLoopExtWebSys, WindowAttributesExtWebSys};
use winit::window::{Window, WindowAttributes};

use crate::scene::Scene;
use crate::viewer::{Opened, Platform, Simulated, Viewer};

/// The id of the canvas the picture is drawn into.
const CANVAS: &str = "view";
/// The id of the element that shows the one-line status.
const STATUS: &str = "status";
/// How many messages may wait for the next frame. A tab in the background draws no frames
/// while the controller keeps sending, so the oldest are dropped beyond this.
const INBOX_LIMIT: usize = 4096;

/// Something the page asked for or passed on.
enum Message {
    Controller(Event),
    Simulate,
    Recenter,
    Clear,
    Magnetometer,
}

thread_local! {
    /// Messages from the page, waiting for the next frame.
    static INBOX: RefCell<VecDeque<Message>> = const { RefCell::new(VecDeque::new()) };
}

fn post(message: Message) {
    INBOX.with_borrow_mut(|inbox| {
        if inbox.len() == INBOX_LIMIT {
            inbox.pop_front();
        }
        inbox.push_back(message);
    });
}

/// The page is looking for a controller or connecting to one.
#[wasm_bindgen]
pub fn controller_searching() {
    post(Message::Controller(Event::Searching));
}

/// The page is connected to a controller and data is on its way.
#[wasm_bindgen]
pub fn controller_connected(name: String, battery: Option<u8>) {
    post(Message::Controller(Event::Connected { name, battery }));
}

/// A notification from the controller's data characteristic. Anything that is not a full
/// data packet is ignored.
#[wasm_bindgen]
pub fn controller_packet(data: &[u8]) {
    if let Ok(packet) = Packet::parse(data) {
        post(Message::Controller(Event::Packet(packet)));
    }
}

/// The page lost the controller.
#[wasm_bindgen]
pub fn controller_disconnected() {
    post(Message::Controller(Event::Disconnected));
}

/// Something went wrong on the page's side of the connection.
#[wasm_bindgen]
pub fn controller_error(message: String) {
    post(Message::Controller(Event::Error(message)));
}

/// Switches to the simulated controller and starts a fresh drawing.
#[wasm_bindgen]
pub fn simulate() {
    post(Message::Simulate);
}

/// Makes where the controller points the new straight ahead.
#[wasm_bindgen]
pub fn recenter() {
    post(Message::Recenter);
}

/// Wipes the drawing.
#[wasm_bindgen]
pub fn clear() {
    post(Message::Clear);
}

/// Turns holding the heading with the magnetometer off, or back on.
#[wasm_bindgen]
pub fn magnetometer() {
    post(Message::Magnetometer);
}

fn element(id: &str) -> Option<Element> {
    web_sys::window()?.document()?.get_element_by_id(id)
}

struct Web {
    /// The simulated controller, while no real one is in use.
    simulated: Option<Simulated>,
    status: Option<Element>,
}

impl Web {
    fn say(&self, text: &str) {
        if let Some(status) = &self.status {
            status.set_text_content(Some(text));
        }
    }
}

impl Platform for Web {
    const CAN_QUIT: bool = false;
    // The browser calls back when it wants the next frame, so there is nothing to poll for.
    const BETWEEN_FRAMES: ControlFlow = ControlFlow::Wait;

    fn window(&self, title: &str) -> Result<WindowAttributes, String> {
        let canvas = element(CANVAS)
            .and_then(|element| element.dyn_into::<HtmlCanvasElement>().ok())
            .ok_or(format!("The page has no canvas with the id {CANVAS:?}."))?;
        Ok(Window::default_attributes()
            .with_title(title)
            .with_canvas(Some(canvas)))
    }

    fn start(&self, work: Pin<Box<dyn Future<Output = ()>>>) {
        wasm_bindgen_futures::spawn_local(work);
    }

    fn update(&mut self, scene: &mut Scene, now: f32) {
        while let Some(message) = INBOX.with_borrow_mut(VecDeque::pop_front) {
            match message {
                Message::Controller(event) => {
                    // A real controller takes over from the simulated one, on a clean dome.
                    if self.simulated.take().is_some() {
                        scene.clear();
                    }
                    scene.on_event(event, now);
                }
                Message::Simulate => {
                    self.simulated = Some(Simulated::new());
                    scene.clear();
                }
                Message::Recenter => scene.recenter(),
                Message::Clear => scene.clear(),
                Message::Magnetometer => scene.toggle_magnetometer(),
            }
        }
        if let Some(simulated) = &mut self.simulated {
            simulated.drain(|event| scene.on_event(event, now));
        }
    }

    fn show_title(&mut self, _: &Window, title: &str) {
        self.say(title);
    }

    fn failed(&mut self, problem: &str) {
        self.say(problem);
        if let Some(status) = &self.status {
            // The page styles a failed status differently.
            let _ = status.set_attribute("data-state", "error");
        }
    }
}

/// Runs when the page loads the module.
#[wasm_bindgen(start)]
fn start() {
    console_error_panic_hook::set_once();
    let mut web = Web {
        simulated: Some(Simulated::new()),
        status: element(STATUS),
    };
    let event_loop = match EventLoop::<Opened>::with_user_event().build() {
        Ok(event_loop) => event_loop,
        Err(error) => {
            web.failed(&format!("Could not start the window system: {error}"));
            return;
        }
    };
    let viewer = Viewer::new(web, event_loop.create_proxy());
    event_loop.spawn_app(viewer);
}
