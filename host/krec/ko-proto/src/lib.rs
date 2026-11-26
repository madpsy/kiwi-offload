//! kbridge's host protocol (kiwi-offload): ask for slices, receive and decode the stream, time every sample.
//!
//! ```no_run
//! use ko_proto::{Client, Event, Request, Route};
//! let mut c = Client::connect("kiwi.local", 9073, std::time::Duration::from_secs(5)).unwrap();
//! c.send(&Request::time(true)).unwrap();
//! c.send(&Request::set(0, 14_175_000.0, ko_proto::Board::KIWISDR.width_for_r(76), Route::Auto, 12)).unwrap();
//! c.poll(std::time::Duration::from_secs(1), &mut |e| if let Event::Samples { ddc, index, iq, .. } = e {
//!     println!("ddc {ddc}: samples {index}.. ({} of them)", iq.len());
//! }).unwrap();
//! ```

mod client;
mod decode;
mod info;
mod wire;

pub use client::Client;
pub use decode::{unpack_group, Decoder, Event, Marker, Stats};
pub use info::{probe, Drops, Gps, Hw, KiwiInfo, ProbeError, HELLO_INFO, KOJ1};
pub use wire::*;
