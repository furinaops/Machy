//! Side-view elevation and sea-skimming terrain profile.

use ratatui::layout::Rect;
use ratatui::style::{Modifier, Style};
use ratatui::symbols::Marker;
use ratatui::text::{Line, Span};
use ratatui::widgets::canvas::{Canvas, Line as CanvasLine};
use ratatui::widgets::{Block, BorderType, Borders};
use ratatui::Frame;

use crate::model::{FlightStatus, Vec3, HARD_ALTITUDE_LIMIT_M};
use crate::sim::Simulation;
use crate::tui::{replay_index, theme, UiState};

const SAMPLES: usize = 160;

fn forward_km(pos: Vec3, sim: &Simulation) -> f64 {
    let dx = pos[0] - sim.mission.origin[0];
    let dy = pos[1] - sim.mission.origin[1];
    let axis = sim.mission.target_axis;
    (dx * axis[0] + dy * axis[1]) / 1000.0
}

pub fn render(f: &mut Frame, area: Rect, sim: &Simulation, ui: &UiState) {
    let replay = replay_index(sim, ui);
    let frame = replay.and_then(|idx| sim.history.get(idx));
    let view_pos = frame.map(|f| f.pos).unwrap_or(sim.state.pos);
    let view_target = frame
        .map(|f| f.target_pos)
        .unwrap_or(sim.mission.target.pos);
    let view_alt = view_pos[2];
    let view_agl = frame.map(|f| f.agl).unwrap_or(sim.state.agl);

    let axis = sim.mission.target_axis;
    let origin = sim.mission.origin;
    let terrain = &sim.mission.terrain;

    let trail_end = replay
        .map(|idx| idx + 1)
        .unwrap_or(sim.history.len())
        .min(sim.history.len());

    // Horizontal extent: launch origin to the furthest point of interest.
    let target_forward = forward_km(view_target, sim);
    let mut x_max = sim.mission.initial_target_range_m / 1000.0;
    x_max = x_max
        .max(target_forward)
        .max(forward_km(view_pos, sim))
        .max(1.0);
    for f in &sim.history[..trail_end] {
        x_max = x_max.max(forward_km(f.pos, sim));
    }
    x_max *= 1.05;

    let mut y_max = HARD_ALTITUDE_LIMIT_M + 5.0;
    let mut terrain_samples: Vec<(f64, f64)> = Vec::with_capacity(SAMPLES + 1);
    for i in 0..=SAMPLES {
        let t = i as f64 / SAMPLES as f64;
        let s_km = t * x_max;
        let s_m = s_km * 1000.0;
        let x = origin[0] + axis[0] * s_m;
        let y = origin[1] + axis[1] * s_m;
        let h = terrain.height_at(x, y);
        y_max = y_max.max(h + 2.0);
        terrain_samples.push((s_km, h.max(0.0)));
    }

    let mut trajectory: Vec<(f64, f64)> = Vec::with_capacity(trail_end + 2);
    for f in &sim.history[..trail_end] {
        let s_km = forward_km(f.pos, sim);
        y_max = y_max.max(f.pos[2] + 2.0);
        trajectory.push((s_km, f.pos[2].max(0.0)));
    }
    let current_s = forward_km(view_pos, sim);
    let last_point = (current_s, view_pos[2].max(0.0));
    if trajectory
        .last()
        .map(|last| (last.0 - last_point.0).abs() > 1e-6 || (last.1 - last_point.1).abs() > 1e-6)
        .unwrap_or(true)
    {
        trajectory.push(last_point);
    }
    y_max = y_max.max(view_alt + 2.0).max(10.0);
    y_max *= 1.12;

    let title = format!(
        " ELEVATION PROFILE // ALT {:.0} M // AGL {:.0} M // SPAN {:.1} KM ",
        view_alt, view_agl, x_max
    );
    let block = Block::default()
        .borders(Borders::ALL)
        .border_type(BorderType::Plain)
        .border_style(theme::dim())
        .title(Span::styled(title, theme::bold_primary()));

    let canvas = Canvas::default()
        .block(block)
        .x_bounds([0.0, x_max])
        .y_bounds([0.0, y_max])
        .background_color(theme::BLACK)
        .marker(Marker::Braille)
        .paint(|ctx| {
            // Altitude scale bar on the left edge.
            ctx.draw(&CanvasLine {
                x1: 0.0,
                y1: 0.0,
                x2: 0.0,
                y2: y_max,
                color: theme::FAINT,
            });
            for frac in [0.25, 0.5, 0.75, 1.0] {
                let y = y_max * frac;
                ctx.draw(&CanvasLine {
                    x1: 0.0,
                    y1: y,
                    x2: x_max * 0.018,
                    y2: y,
                    color: theme::GRID,
                });
                ctx.print(
                    x_max * 0.024,
                    y,
                    Line::from(Span::styled(
                        format!("{:.0}", y),
                        Style::default().fg(theme::GRID),
                    )),
                );
            }

            // Distance ticks along the baseline.
            for i in 0..=3 {
                let frac = i as f64 / 4.0;
                let x = x_max * frac;
                ctx.draw(&CanvasLine {
                    x1: x,
                    y1: 0.0,
                    x2: x,
                    y2: y_max * 0.03,
                    color: theme::GRID,
                });
                ctx.print(
                    x,
                    y_max * 0.04,
                    Line::from(Span::styled(
                        format!("{:.0}km", x),
                        Style::default().fg(theme::GRID),
                    )),
                );
            }

            // Terrain profile.
            for pair in terrain_samples.windows(2) {
                let (x1, y1) = pair[0];
                let (x2, y2) = pair[1];
                ctx.draw(&CanvasLine {
                    x1,
                    y1,
                    x2,
                    y2,
                    color: theme::GRID,
                });
            }

            // Sea-skimming ceiling for Hard/Custom rules.
            if sim.mission.is_hard_rules() {
                ctx.draw(&CanvasLine {
                    x1: 0.0,
                    y1: HARD_ALTITUDE_LIMIT_M,
                    x2: x_max,
                    y2: HARD_ALTITUDE_LIMIT_M,
                    color: theme::MID,
                });
                ctx.print(
                    x_max * 0.02,
                    HARD_ALTITUDE_LIMIT_M,
                    Line::from(Span::styled(
                        "SKIM 35M LIMIT",
                        Style::default()
                            .fg(theme::HIGH)
                            .add_modifier(Modifier::BOLD),
                    )),
                );
            }

            // Missile altitude curve.
            for pair in trajectory.windows(2) {
                let (x1, y1) = pair[0];
                let (x2, y2) = pair[1];
                ctx.draw(&CanvasLine {
                    x1,
                    y1,
                    x2,
                    y2,
                    color: theme::HIGH,
                });
            }

            // Launch origin marker.
            let origin_ground = terrain.height_at(origin[0], origin[1]);
            ctx.draw(&CanvasLine {
                x1: 0.0,
                y1: origin_ground,
                x2: 0.0,
                y2: origin[2],
                color: theme::GRID,
            });
            ctx.print(
                0.0,
                origin[2],
                Line::from(Span::styled("LCH", theme::dim())),
            );

            // Target marker.
            let target_ground = terrain.height_at(view_target[0], view_target[1]);
            ctx.draw(&CanvasLine {
                x1: target_forward,
                y1: target_ground,
                x2: target_forward,
                y2: view_target[2],
                color: theme::MID,
            });
            ctx.print(
                target_forward,
                view_target[2],
                Line::from(Span::styled("TGT", theme::warning())),
            );

            // Current missile position (hidden on the pad before launch).
            if sim.status != FlightStatus::Ready || replay.is_some() {
                ctx.print(
                    current_s,
                    view_alt,
                    Line::from(Span::styled(
                        "▲",
                        Style::default()
                            .fg(theme::HIGH)
                            .add_modifier(Modifier::BOLD),
                    )),
                );
            }
        });
    f.render_widget(canvas, area);
}
