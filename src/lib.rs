//! Tactical supersonic missile avionics and flight simulator.
//!
//! The crate is split into a library (physics, mission generation, avionics
//! bus, and TUI widgets) plus a thin binary entry point in `main.rs`.

pub mod bus;
pub mod config;
pub mod mission;
pub mod model;
pub mod physics;
pub mod sim;
pub mod tui;
