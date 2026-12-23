//! The contract between the viewer (`datum-view`, wasm) and its server (`datum-cli`,
//! `serve/` + `mcp/`). Both ends compile this crate, so the types are the protocol. Pure
//! Rust, no I/O, builds for `wasm32-unknown-unknown`.
//!
//! - **Scene** ([`scene`]): one build's geometry. Server to viewer, in BINARY WebSocket frames,
//!   a body each ([`codec`], [`chunk`]): of the next build only what the viewer does not hold.
//! - **Session** ([`session`]): everything else, one JSON TEXT frame per message:
//!   [`session::ClientMsg`] from the viewer, [`session::ServerMsg`] to it.
//! - **Mounting** ([`mounting`]): how the assemblies of a scene go together, and the maths of
//!   where every body stands while they do or when they are pulled apart.
//!
//! The first byte of a binary frame and [`session::ClientMsg::Hello`] /
//! [`session::ServerMsg::Hello`] carry [`PROTO_VERSION`]; a viewer that meets another
//! version shows "reload the page" and stops.
//!
//! Lengths are mm, angles degrees, directions unit vectors.

pub mod chunk;
pub mod codec;
pub mod mounting;
pub mod scene;
pub mod session;

pub use chunk::*;
pub use codec::*;
pub use mounting::*;
pub use scene::*;
pub use session::*;

/// Raised by every incompatible change of any type in this crate.
pub const PROTO_VERSION: u8 = 8;

/// The largest text (bytes) a [`session::ViewerMessage`] may carry; the server rejects more.
pub const MAX_MESSAGE_TEXT: usize = 8 * 1024;

/// The most picks a [`session::ViewerMessage`] may have; the server rejects more.
pub const MAX_PICKS: usize = 100;

/// The most measurements a [`session::ViewerMessage`] may have; the server rejects more.
pub const MAX_MEASUREMENTS: usize = 100;

/// The most parameters a [`session::ViewerMessage`] may have; the server rejects more.
pub const MAX_PARAMETERS: usize = 100;

/// The largest JSON frame (bytes) the server accepts from a viewer.
pub const MAX_CLIENT_FRAME: usize = 4 * 1024 * 1024;
