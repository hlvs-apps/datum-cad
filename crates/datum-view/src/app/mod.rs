//! The viewer's window: everything around the 3D view, and the connection to the server.

/// The app, the same in the browser and natively.
pub struct ViewerApp {
    server: String,
}

impl ViewerApp {
    /// `server` is the WebSocket address (`ws://host:port/ws`).
    pub fn new(_cc: &eframe::CreationContext<'_>, server: String) -> Self {
        ViewerApp { server }
    }
}

impl eframe::App for ViewerApp {
    fn ui(&mut self, ui: &mut egui::Ui, _frame: &mut eframe::Frame) {
        ui.label(format!("datum viewer: {}", self.server));
    }
}
