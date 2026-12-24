//! Strict monochrome phosphor-green CRT palette shared by every TUI pane.
//!
//! Hierarchy comes from luminance steps and terminal attributes (bold /
//! reverse video), never from hue. Everything is drawn in shades of green on
//! black: `HIGH` for active alerts, `PHOSPHOR` for primary readouts, `MID` for
//! secondary instrumentation, `GRID` for scales and borders, and `FAINT` for
//! inactive traces.

use ratatui::style::{Color, Modifier, Style};

pub const HIGH: Color = Color::Rgb(0x7A, 0xFF, 0x7A);
/// The single non-green instrument accent: hostile/target symbology only.
pub const TARGET_YELLOW: Color = Color::Rgb(0xFF, 0xD7, 0x33);
pub const PHOSPHOR: Color = Color::Rgb(0x33, 0xFF, 0x33);
pub const MID: Color = Color::Rgb(0x1E, 0xB0, 0x1E);
pub const GRID: Color = Color::Rgb(0x11, 0x66, 0x11);
pub const FAINT: Color = Color::Rgb(0x09, 0x3A, 0x09);
pub const BLACK: Color = Color::Rgb(0x00, 0x00, 0x00);

pub fn primary() -> Style {
    Style::default().fg(PHOSPHOR)
}

pub fn secondary() -> Style {
    Style::default().fg(MID)
}

pub fn dim() -> Style {
    Style::default().fg(GRID)
}

pub fn faint() -> Style {
    Style::default().fg(FAINT)
}

/// Alert/caution text: brightest phosphor, bold. Paired with explicit text
/// markers (`!`, `WRN`, `ACK`) since colour alone never carries meaning.
pub fn warning() -> Style {
    Style::default().fg(HIGH).add_modifier(Modifier::BOLD)
}

/// Fault/error emphasis: inverse video, the classic monochrome terminal
/// attention cue. Always accompanied by a textual status code.
pub fn fault() -> Style {
    Style::default()
        .fg(BLACK)
        .bg(PHOSPHOR)
        .add_modifier(Modifier::BOLD)
}

/// High-visibility inverse chip for headers, verdicts and active modes.
pub fn inverse() -> Style {
    Style::default()
        .fg(BLACK)
        .bg(PHOSPHOR)
        .add_modifier(Modifier::BOLD)
}

/// Quiet inverse chip for labels that should read as backlit annunciators.
pub fn inverse_dim() -> Style {
    Style::default()
        .fg(BLACK)
        .bg(MID)
        .add_modifier(Modifier::BOLD)
}

pub fn bold_primary() -> Style {
    Style::default().fg(PHOSPHOR).add_modifier(Modifier::BOLD)
}

pub fn target() -> Style {
    Style::default()
        .fg(TARGET_YELLOW)
        .add_modifier(Modifier::BOLD)
}

pub fn debug() -> Style {
    Style::default().fg(MID).add_modifier(Modifier::BOLD)
}

pub fn panel_bg() -> Style {
    Style::default().bg(BLACK).fg(PHOSPHOR)
}
