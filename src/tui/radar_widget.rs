//! Top-down PPI radar scope.
//!
//! Renders the missile simulation in direct Cartesian kilometre coordinates:
//! Braille canvas with an ASCII fallback, aspect-corrected geometry,
//! concentric range rings, a decaying rotating sweep, and the floating TARGET
//! track overlay. Own-ship is a blinking dot; the target is a steady yellow
//! triangle.

use std::time::{SystemTime, UNIX_EPOCH};

use ratatui::layout::Rect;
use ratatui::style::{Color, Modifier, Style};
use ratatui::symbols::Marker;
use ratatui::text::{Line as TextLine, Span};
use ratatui::widgets::canvas::{Canvas, Circle, Line as CanvasLine, Points};
use ratatui::widgets::{Block, BorderType, Borders, Clear, Paragraph, Wrap};
use ratatui::Frame;

use crate::mission::Mission;
use crate::model::FlightStatus;
use crate::model::Vec3;
use crate::sim::Simulation;
use crate::tui::{replay_index, theme, UiState};

pub const SWEEP_PERIOD_MS: u64 = 4500;
pub const MIN_RANGE_KM: f64 = 1.0;
pub const RING_RADII_KM: [f64; 3] = [10.0, 25.0, 50.0];
/// Assumed height-to-width ratio of a terminal cell.
/// Braille dots are 2x4 per cell, which makes a single dot square at this ratio.
const CELL_ASPECT: f64 = 2.0;
const MIN_RADAR_ASPECT: f64 = 0.25;
const MAX_RADAR_ASPECT: f64 = 4.0;
const DEFAULT_RANGE_KM: f64 = 50.0;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum RadarRenderer {
    Canvas,
    Ascii,
}

/// Display settings for range, aspect correction, renderer, and labels.
#[derive(Clone, Copy, Debug)]
pub struct RadarSettings {
    pub range_km: f64,
    /// `0.0` selects automatic isotropic cell-aspect correction.
    pub aspect: f64,
    pub renderer: RadarRenderer,
    pub show_labels: bool,
}

impl Default for RadarSettings {
    fn default() -> Self {
        Self {
            range_km: DEFAULT_RANGE_KM,
            aspect: 0.0,
            renderer: RadarRenderer::Canvas,
            show_labels: true,
        }
    }
}

#[derive(Clone, Copy)]
pub struct RadarTheme {
    pub accent: Color,
    pub dim: Color,
    pub fav: Color,
    pub warn: Color,
    pub highlight: Color,
    pub panel_bg: Color,
}

impl RadarTheme {
    pub fn phosphor() -> Self {
        Self {
            accent: theme::HIGH,
            dim: theme::GRID,
            fav: theme::TARGET_YELLOW,
            warn: theme::MID,
            highlight: theme::HIGH,
            panel_bg: theme::BLACK,
        }
    }
}

/// The visible rectangle may extend past the outer range ring.
#[derive(Clone, Copy, Debug)]
pub(crate) struct RadarGeometry {
    range_km: f64,
    x_half: f64,
    y_half: f64,
}

pub(crate) struct Projection {
    distance: f64,
    bearing: f64,
    pub(crate) position: Option<(f64, f64)>,
}

pub(crate) fn sanitize_radar_aspect(aspect: f64) -> f64 {
    if !aspect.is_finite() || aspect <= 0.0 {
        0.0
    } else {
        aspect.clamp(MIN_RADAR_ASPECT, MAX_RADAR_ASPECT)
    }
}

impl RadarGeometry {
    fn for_area(settings: &RadarSettings, area: Rect) -> Self {
        Self::resolve(
            settings.aspect,
            settings.range_km,
            area.width.saturating_sub(2) as f64,
            area.height.saturating_sub(2) as f64,
        )
    }

    /// `inner_w` x `inner_h` is the drawable panel size in cells (borders excluded).
    pub(crate) fn resolve(
        configured_aspect: f64,
        range_km: f64,
        inner_w: f64,
        inner_h: f64,
    ) -> Self {
        let range = range_km.max(MIN_RANGE_KM);
        let aspect = sanitize_radar_aspect(configured_aspect);
        if aspect > 0.0 {
            // Manual override: keep X pinned to +/-range and scale Y.
            return Self {
                range_km: range,
                x_half: range,
                y_half: range * aspect,
            };
        }

        // Auto: cells are CELL_ASPECT times taller than wide, and one unit spans
        // inner_w cells horizontally versus inner_h cells vertically, so the
        // isotropic aspect is CELL_ASPECT * inner_h / inner_w.
        let aspect = if inner_w > 0.0 && inner_h > 0.0 {
            CELL_ASPECT * inner_h / inner_w
        } else {
            1.0
        };
        Self {
            range_km: range,
            x_half: (range / aspect).max(range),
            y_half: (range * aspect).max(range),
        }
    }

    /// Project direct Cartesian ENU kilometre offsets `(east, north)` from the
    /// radar centre (launch origin).
    pub(crate) fn project_cartesian(&self, east: f64, north: f64) -> Projection {
        let distance = (east * east + north * north).sqrt();
        let mut bearing = east.atan2(north).to_degrees();
        if bearing < 0.0 {
            bearing += 360.0;
        }
        let visible = east.abs() <= self.x_half && north.abs() <= self.y_half;
        Projection {
            distance,
            bearing,
            position: visible.then_some((east, north)),
        }
    }

    fn ring_radii(&self) -> impl Iterator<Item = f64> {
        RING_RADII_KM.into_iter()
    }

    /// Intersect the rotating ray with the first panel edge it meets.
    fn sweep_end(&self, angle: f64) -> (f64, f64) {
        let (dx, dy) = angle.sin_cos();
        let scale = (dx.abs() / self.x_half).max(dy.abs() / self.y_half);
        (
            (dx / scale).clamp(-self.x_half, self.x_half),
            (dy / scale).clamp(-self.y_half, self.y_half),
        )
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum PointKind {
    Trail,
    Missile,
    Target,
    Decoy,
    Booster,
}

#[derive(Clone, Copy)]
struct RadarPoint {
    x: f64,
    y: f64,
    kind: PointKind,
}

struct RadarLabel {
    x: f64,
    y: f64,
    text: String,
    fav: bool,
}

struct RadarData {
    points: Vec<RadarPoint>,
    geometry: RadarGeometry,
    selection: Option<RadarSelection>,
    labels: Vec<RadarLabel>,
}

struct RadarSelection {
    lines: Vec<String>,
}

fn to_km(pos: Vec3, mission: &Mission) -> (f64, f64) {
    (
        (pos[0] - mission.origin[0]) / 1000.0,
        (pos[1] - mission.origin[1]) / 1000.0,
    )
}

fn collect_data(
    sim: &Simulation,
    ui: &UiState,
    settings: &RadarSettings,
    geometry: RadarGeometry,
) -> Option<RadarData> {
    let mission = &sim.mission;
    let replay = replay_index(sim, ui);
    let frame = replay.and_then(|idx| sim.history.get(idx));

    let state_pos = frame.map(|f| f.pos).unwrap_or(sim.state.pos);
    let target_pos = frame.map(|f| f.target_pos).unwrap_or(mission.target.pos);

    let mut raw: Vec<RadarPoint> = Vec::new();

    // Launch origin marker at the radar centre.
    raw.push(RadarPoint {
        x: 0.0,
        y: 0.0,
        kind: PointKind::Trail,
    });

    // Historical missile positions become the `current = false` trail.
    let trail_end = replay
        .map(|idx| idx + 1)
        .unwrap_or(sim.history.len())
        .min(sim.history.len());
    let (me, mn) = to_km(state_pos, mission);
    // Braille trail dots occupy the same cell as any `print` glyph, so leave
    // a small gap around the live missile marker; otherwise the blinking dot
    // is overpainted by the newest trail point.
    let cull_km = (geometry.range_km * 0.03).clamp(0.5, 3.0);
    for frame in &sim.history[..trail_end] {
        let (east, north) = to_km(frame.pos, mission);
        if ((east - me).powi(2) + (north - mn).powi(2)).sqrt() < cull_km {
            continue;
        }
        raw.push(RadarPoint {
            x: east,
            y: north,
            kind: PointKind::Trail,
        });
    }

    // Active missile marker (suppressed on the pad before launch).
    if sim.status != FlightStatus::Ready {
        raw.push(RadarPoint {
            x: me,
            y: mn,
            kind: PointKind::Missile,
        });
    }

    // Target blip: steady yellow triangle rendered by render_canvas.
    let (te, tn) = to_km(target_pos, mission);
    raw.push(RadarPoint {
        x: te,
        y: tn,
        kind: PointKind::Target,
    });

    // Jettisoned booster debris and chaff decoys.
    if let Some(debris) = &sim.state.booster_debris {
        let (be, bn) = to_km(debris.pos, mission);
        raw.push(RadarPoint {
            x: be,
            y: bn,
            kind: PointKind::Booster,
        });
    }
    for decoy in &mission.decoys {
        let (de, dn) = to_km(decoy.pos, mission);
        raw.push(RadarPoint {
            x: de,
            y: dn,
            kind: PointKind::Decoy,
        });
    }

    let mut points = Vec::with_capacity(raw.len());
    let mut labels = Vec::new();
    for point in raw {
        let projection = geometry.project_cartesian(point.x, point.y);
        if let Some((ex, ny)) = projection.position {
            points.push(RadarPoint {
                x: ex,
                y: ny,
                ..point
            });
        }
        if settings.show_labels && point.kind == PointKind::Target {
            if let Some((ex, ny)) = projection.position {
                labels.push(RadarLabel {
                    x: ex,
                    y: ny,
                    text: "TGT".to_string(),
                    fav: true,
                });
            }
        }
    }

    // Floating TARGET overlay.
    let missile_km = to_km(state_pos, mission);
    let target_km = to_km(target_pos, mission);
    let rel_east = target_km.0 - missile_km.0;
    let rel_north = target_km.1 - missile_km.1;
    let rel_projection = geometry.project_cartesian(rel_east, rel_north);
    let rng_km = rel_projection.distance;
    let brg = rel_projection.bearing;
    let target_projection = geometry.project_cartesian(target_km.0, target_km.1);
    let closing_mach = frame
        .map(|f| f.closing_mach)
        .unwrap_or_else(|| sim.closing_mach());
    let closing_text = if sim.status == FlightStatus::Ready
        || sim.status == FlightStatus::Finished && frame.is_none()
    {
        "---".to_string()
    } else {
        format!("Mach {closing_mach:.2}")
    };
    let mut lines = vec![
        format!("RNG/BRG  {:.2} km / {:.0}°", rng_km, brg),
        format!("ALT      {:.1} m", target_pos[2]),
        format!("CLOSING  {closing_text}"),
    ];
    if target_projection.position.is_none() {
        lines.push("RADAR    OUT OF RANGE".to_string());
    }
    let selection = Some(RadarSelection { lines });

    Some(RadarData {
        points,
        geometry,
        selection,
        labels,
    })
}

pub fn render(f: &mut Frame, area: Rect, sim: &Simulation, ui: &UiState, settings: RadarSettings) {
    let geometry = RadarGeometry::for_area(&settings, area);
    let data = match collect_data(sim, ui, &settings, geometry) {
        Some(data) => data,
        None => {
            render_empty(f, area);
            return;
        }
    };

    let use_canvas = matches!(settings.renderer, RadarRenderer::Canvas);
    if use_canvas && area.width >= 8 && area.height >= 6 {
        let rtheme = RadarTheme::phosphor();
        render_canvas(f, area, &data, rtheme);
    } else {
        let rtheme = RadarTheme::phosphor();
        render_ascii(f, area, &data, rtheme);
    }

    if let Some(selection) = &data.selection {
        render_selection_panel(f, area, RadarTheme::phosphor(), selection);
    }
}

fn render_empty(f: &mut Frame, area: Rect) {
    let block = Block::default()
        .borders(Borders::ALL)
        .border_type(BorderType::Plain)
        .border_style(theme::dim())
        .title(Span::styled(" PPI RADAR ", theme::bold_primary()));
    let paragraph = Paragraph::new(vec![TextLine::from(Span::styled(
        "NO POSITION DATA",
        theme::dim(),
    ))])
    .block(block)
    .wrap(Wrap { trim: true })
    .style(theme::panel_bg());
    f.render_widget(paragraph, area);
}

fn render_canvas(f: &mut Frame, area: Rect, data: &RadarData, rtheme: RadarTheme) {
    let geometry = data.geometry;
    let x_bounds = [-geometry.x_half, geometry.x_half];
    let y_bounds = [-geometry.y_half, geometry.y_half];
    let (sweep_x, sweep_y) = geometry.sweep_end(sweep_angle(SWEEP_PERIOD_MS));
    let blink_on = now_ms() % 600 < 300;

    let mut trail = Vec::new();

    for point in &data.points {
        if point.kind == PointKind::Trail && (point.x.abs() > 1e-9 || point.y.abs() > 1e-9) {
            trail.push((point.x, point.y));
        }
    }

    let block = Block::default()
        .borders(Borders::ALL)
        .border_type(BorderType::Plain)
        .border_style(theme::dim())
        .title(Span::styled(
            format!(
                " PPI RADAR // RNG {:.0} KM // RINGS 10/25/50 // N-UP ",
                geometry.range_km
            ),
            theme::bold_primary(),
        ));
    let canvas = Canvas::default()
        .block(block)
        .x_bounds(x_bounds)
        .y_bounds(y_bounds)
        .background_color(rtheme.panel_bg)
        .marker(Marker::Braille)
        .paint(|ctx| {
            for radius in geometry.ring_radii() {
                ctx.draw(&Circle {
                    x: 0.0,
                    y: 0.0,
                    radius,
                    color: rtheme.dim,
                });
            }
            ctx.draw(&CanvasLine {
                x1: -geometry.x_half,
                y1: 0.0,
                x2: geometry.x_half,
                y2: 0.0,
                color: rtheme.dim,
            });
            ctx.draw(&CanvasLine {
                x1: 0.0,
                y1: -geometry.y_half,
                x2: 0.0,
                y2: geometry.y_half,
                color: rtheme.dim,
            });
            // Phosphor-decay sweep: trailing spokes fade toward the grid
            // luminance before the bright leading edge.
            for (lag, color) in [(0.10, theme::GRID), (0.05, theme::MID)] {
                let (tx, ty) = geometry.sweep_end(sweep_angle(SWEEP_PERIOD_MS) - lag);
                ctx.draw(&CanvasLine {
                    x1: 0.0,
                    y1: 0.0,
                    x2: tx,
                    y2: ty,
                    color,
                });
            }
            ctx.draw(&CanvasLine {
                x1: 0.0,
                y1: 0.0,
                x2: sweep_x,
                y2: sweep_y,
                color: rtheme.warn,
            });
            if !trail.is_empty() {
                ctx.draw(&Points {
                    coords: &trail,
                    color: rtheme.dim,
                });
            }

            // Launch origin and range-ring labels.
            ctx.print(
                0.0,
                0.0,
                TextLine::from(Span::styled(
                    "LCH",
                    Style::default().fg(rtheme.dim).add_modifier(Modifier::BOLD),
                )),
            );
            for radius in geometry.ring_radii() {
                let label_r = radius * std::f64::consts::FRAC_1_SQRT_2;
                ctx.print(
                    label_r,
                    label_r,
                    TextLine::from(Span::styled(
                        format!("{radius:.0}KM"),
                        Style::default().fg(rtheme.dim),
                    )),
                );
            }

            // Compass bearing ticks on the scope bezel.
            ctx.print(
                0.0,
                geometry.y_half * 0.94,
                TextLine::from(Span::styled("000", Style::default().fg(rtheme.dim))),
            );
            ctx.print(
                geometry.x_half * 0.94,
                0.0,
                TextLine::from(Span::styled("090", Style::default().fg(rtheme.dim))),
            );
            ctx.print(
                0.0,
                -geometry.y_half * 0.94,
                TextLine::from(Span::styled("180", Style::default().fg(rtheme.dim))),
            );
            ctx.print(
                -geometry.x_half * 0.94,
                0.0,
                TextLine::from(Span::styled("270", Style::default().fg(rtheme.dim))),
            );

            if !data.labels.is_empty() {
                // Keep the text label two scope rows clear of the target
                // glyph so it can never overprint the triangle.
                let inner_rows = area.height.saturating_sub(2).max(1) as f64;
                let label_offset = geometry.y_half * 2.0 / inner_rows;
                for label in &data.labels {
                    let color = if label.fav { rtheme.fav } else { rtheme.dim };
                    ctx.print(
                        label.x,
                        label.y + label_offset,
                        TextLine::from(Span::styled(
                            label.text.clone(),
                            Style::default().fg(color),
                        )),
                    );
                }
            }
            // Low-priority debris/decoy markers first, then live tracks on
            // top so nothing can overprint the blinking missile dot or the
            // yellow target triangle when they share a character cell.
            for pass in 0..3u8 {
                for point in &data.points {
                    let priority = match point.kind {
                        PointKind::Trail | PointKind::Decoy | PointKind::Booster => 0,
                        PointKind::Missile => 1,
                        PointKind::Target => 2,
                    };
                    if priority != pass {
                        continue;
                    }
                    let cp = (point.x, point.y);
                    match point.kind {
                        PointKind::Trail => {}
                        PointKind::Missile => {
                            // Own-ship track: soft blinking phosphor dot.
                            let (glyph, color) = if blink_on {
                                ("●", rtheme.accent)
                            } else {
                                ("·", rtheme.dim)
                            };
                            ctx.print(
                                point.x,
                                point.y,
                                TextLine::from(Span::styled(
                                    glyph,
                                    Style::default().fg(color).add_modifier(Modifier::BOLD),
                                )),
                            );
                        }
                        PointKind::Target => {
                            // Hostile track: steady small yellow triangle.
                            ctx.print(
                                point.x,
                                point.y,
                                TextLine::from(Span::styled(
                                    "▴",
                                    Style::default().fg(rtheme.fav).add_modifier(Modifier::BOLD),
                                )),
                            );
                        }
                        PointKind::Decoy => {
                            ctx.draw(&Points {
                                coords: &[cp],
                                color: rtheme.warn,
                            });
                        }
                        PointKind::Booster => {
                            ctx.print(
                                point.x,
                                point.y,
                                TextLine::from(Span::styled("□", Style::default().fg(rtheme.dim))),
                            );
                        }
                    }
                }
            }
        });
    f.render_widget(canvas, area);
}

fn render_ascii(f: &mut Frame, area: Rect, data: &RadarData, rtheme: RadarTheme) {
    let width = area.width.saturating_sub(2) as usize;
    let height = area.height.saturating_sub(2) as usize;
    if width == 0 || height == 0 {
        return;
    }

    let geometry = data.geometry;
    let span_x = width.saturating_sub(1) as f64;
    let span_y = height.saturating_sub(1) as f64;

    let mut grid = vec![vec![(' ', 0u8); width]; height];
    let cell = |x: f64, y: f64| {
        let col = (span_x * 0.5 + x * (span_x * 0.5 / geometry.x_half)).round() as usize;
        let row = (span_y * 0.5 - y * (span_y * 0.5 / geometry.y_half)).round() as usize;
        (
            col.min(width.saturating_sub(1)),
            row.min(height.saturating_sub(1)),
        )
    };
    let (cx, cy) = cell(0.0, 0.0);
    set_grid(&mut grid, cx, cy, '+', 1);

    let (sweep_x, sweep_y) = geometry.sweep_end(sweep_angle(SWEEP_PERIOD_MS));
    let steps = width.max(height);
    for step in 0..=steps {
        let t = step as f64 / steps as f64;
        let (x, y) = cell(t * sweep_x, t * sweep_y);
        set_grid(&mut grid, x, y, ':', 0);
    }

    for point in &data.points {
        let (x, y) = cell(point.x, point.y);
        let (ch, prio) = ascii_point_marker(point);
        set_grid(&mut grid, x, y, ch, prio);
    }

    let mut lines = Vec::with_capacity(height);
    for row in grid {
        let line: String = row.into_iter().map(|(ch, _)| ch).collect();
        lines.push(TextLine::from(Span::styled(
            line,
            Style::default().fg(rtheme.dim),
        )));
    }

    let block = Block::default()
        .borders(Borders::ALL)
        .border_type(BorderType::Plain)
        .border_style(theme::dim())
        .title(Span::styled(
            format!(
                " PPI RADAR // RNG {:.0} KM // RINGS 10/25/50 // N-UP ",
                geometry.range_km
            ),
            theme::bold_primary(),
        ));
    let paragraph = Paragraph::new(lines)
        .block(block)
        .style(Style::default().bg(rtheme.panel_bg));
    f.render_widget(paragraph, area);
}

fn render_selection_panel(
    f: &mut Frame,
    area: Rect,
    rtheme: RadarTheme,
    selection: &RadarSelection,
) {
    if selection.lines.is_empty() || area.width < 14 || area.height < 8 {
        return;
    }
    let mut height = selection.lines.len() as u16 + 2;
    height = height.min(area.height.saturating_sub(2)).max(6);
    let mut width = 30u16.min(area.width.saturating_sub(2));
    if width < 14 {
        width = area.width.saturating_sub(2).max(14);
    }
    let x = area.x.saturating_add(1);
    let y = area
        .y
        .saturating_add(area.height.saturating_sub(height + 1));
    let panel = Rect {
        x,
        y,
        width,
        height,
    };
    let block = Block::default()
        .borders(Borders::ALL)
        .border_type(BorderType::Plain)
        .border_style(theme::secondary())
        .title(Span::styled(" TARGET TRACK ", theme::target()));
    let mut styled_lines = Vec::new();
    for line in &selection.lines {
        // Split the fixed-width label column from the value so labels sit one
        // luminance step below the readout.
        let styled = if let Some((label, value)) = line.split_once("  ") {
            TextLine::from(vec![
                Span::styled(format!("{label:<8}"), theme::dim()),
                Span::styled(
                    value.trim_start().to_string(),
                    Style::default()
                        .fg(rtheme.accent)
                        .add_modifier(Modifier::BOLD),
                ),
            ])
        } else {
            TextLine::from(Span::styled(
                line.clone(),
                Style::default()
                    .fg(rtheme.accent)
                    .add_modifier(Modifier::BOLD),
            ))
        };
        styled_lines.push(styled);
    }
    let paragraph = Paragraph::new(styled_lines)
        .block(block)
        .style(Style::default().bg(rtheme.panel_bg))
        .wrap(Wrap { trim: true });
    f.render_widget(Clear, panel);
    f.render_widget(paragraph, panel);
}

fn ascii_point_marker(point: &RadarPoint) -> (char, u8) {
    match point.kind {
        PointKind::Trail => ('o', 1),
        PointKind::Missile => ('M', 4),
        PointKind::Target => ('T', 5),
        PointKind::Decoy => ('d', 2),
        PointKind::Booster => ('b', 3),
    }
}

fn set_grid(grid: &mut [Vec<(char, u8)>], x: usize, y: usize, ch: char, prio: u8) {
    if let Some(row) = grid.get_mut(y) {
        if let Some(cell) = row.get_mut(x) {
            if prio >= cell.1 {
                *cell = (ch, prio);
            }
        }
    }
}

fn now_ms() -> u64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map(|d| d.as_millis() as u64)
        .unwrap_or(0)
}

fn sweep_angle(period_ms: u64) -> f64 {
    if period_ms == 0 {
        return 0.0;
    }
    let sweep_pos = (now_ms() % period_ms) as f64 / period_ms as f64;
    sweep_pos * std::f64::consts::TAU
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn auto_geometry_is_isotropic_and_keeps_range_circle_visible() {
        for (inner_w, inner_h) in [(100.0, 20.0), (40.0, 20.0), (20.0, 100.0), (7.0, 5.0)] {
            let range = 50.0;
            let geo = RadarGeometry::resolve(0.0, range, inner_w, inner_h);
            assert!(geo.x_half >= range && geo.y_half >= range);
            let horizontal = geo.x_half / inner_w;
            let vertical = geo.y_half / (CELL_ASPECT * inner_h);
            assert!(
                (horizontal - vertical).abs() <= 1e-9 * horizontal.max(vertical),
                "not isotropic for {inner_w}x{inner_h}: {geo:?}"
            );
        }
    }

    #[test]
    fn manual_aspect_keeps_x_at_range_and_scales_y() {
        let geo = RadarGeometry::resolve(1.5, 100.0, 100.0, 30.0);
        assert_eq!(geo.y_half / geo.x_half, 1.5);
        assert_eq!(geo.x_half, 100.0);
        assert_eq!(geo.y_half, 150.0);
    }

    #[test]
    fn manual_aspect_is_clamped() {
        let geo = RadarGeometry::resolve(0.05, 100.0, 100.0, 30.0);
        assert_eq!(geo.y_half / geo.x_half, MIN_RADAR_ASPECT);
        assert_eq!(geo.y_half, 100.0 * MIN_RADAR_ASPECT);
    }

    #[test]
    fn rings_are_ten_twentyfive_and_fifty_km_and_sweep_reaches_edge() {
        for (width, height) in [(120., 10.), (20., 80.), (40., 20.), (0., 0.)] {
            let geometry = RadarGeometry::resolve(0.0, 50.0, width, height);
            assert_eq!(
                geometry.ring_radii().collect::<Vec<_>>(),
                [10.0, 25.0, 50.0]
            );
            for degree in 0..360 {
                let (x, y) = geometry.sweep_end(f64::from(degree).to_radians());
                assert!(x.abs() <= geometry.x_half && y.abs() <= geometry.y_half);
                assert!(
                    (x.abs() - geometry.x_half).abs() < 1e-9
                        || (y.abs() - geometry.y_half).abs() < 1e-9
                );
            }
        }
    }

    #[test]
    fn target_is_a_yellow_triangle_and_missile_is_a_dot() {
        use crate::config::Config;
        use crate::model::Tier;
        use crate::sim::Simulation;
        use crate::tui::UiState;
        use ratatui::backend::TestBackend;
        use ratatui::Terminal;

        let mut sim = Simulation::new(Config::default(), Tier::Easy, 8492, true).unwrap();
        sim.launch();
        for _ in 0..1000 {
            sim.step_tick();
        }
        let ui = UiState::default();
        let mut terminal = Terminal::new(TestBackend::new(150, 45)).unwrap();
        terminal.draw(|f| crate::tui::render(f, &sim, &ui)).unwrap();
        let buffer = terminal.backend().buffer();
        let yellow = Color::Rgb(0xFF, 0xD7, 0x33);
        let mut triangle = false;
        let mut missile = false;
        for y in 1..30 {
            for x in 0..82 {
                let cell = buffer.cell((x, y)).unwrap();
                if cell.symbol() == "▴" && cell.fg == yellow {
                    triangle = true;
                }
                if matches!(cell.symbol(), "●" | "·")
                    && matches!(cell.fg, theme::HIGH | theme::GRID)
                {
                    missile = true;
                }
            }
        }
        assert!(triangle, "target triangle missing from radar");
        assert!(missile, "missile blink dot missing from radar");
    }

    #[test]
    fn projection_uses_direct_cartesian_km() {
        let geo = RadarGeometry::resolve(0.0, 50.0, 60.0, 20.0);
        let east = geo.project_cartesian(30.0, 0.0);
        assert_eq!(east.position, Some((30.0, 0.0)));
        assert!((east.distance - 30.0).abs() < 1e-9);
        assert!((east.bearing - 90.0).abs() < 1e-9);
        let north = geo.project_cartesian(0.0, 40.0);
        assert!((north.bearing - 0.0).abs() < 1e-9);
        let far = geo.project_cartesian(0.0, 500.0);
        assert!(far.position.is_none());
    }
}
