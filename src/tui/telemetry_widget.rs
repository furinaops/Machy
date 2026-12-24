//! Avionics bus health table and live telemetry / event log pane.

use ratatui::layout::Rect;
use ratatui::style::{Modifier, Style};
use ratatui::text::{Line, Span};
use ratatui::widgets::{Block, BorderType, Borders, Paragraph, Wrap};
use ratatui::Frame;

use crate::bus::ModuleStatus;
use crate::mission::scoring::Scorecard;
use crate::model::FlightStatus;
use crate::sim::{LogKind, Simulation};
use crate::tui::{replay_index, theme, TelemetryDetail, UiState};

fn truncate_chars(text: &str, max_chars: usize) -> String {
    if max_chars == 0 {
        return String::new();
    }
    let count = text.chars().count();
    if count <= max_chars {
        return text.to_string();
    }
    if max_chars <= 1 {
        return "…".to_string();
    }
    let mut out: String = text.chars().take(max_chars - 1).collect();
    out.push('…');
    out
}

fn format_debug_value(value: &serde_json::Value) -> String {
    let text = match value {
        serde_json::Value::String(s) => s.clone(),
        other => other.to_string(),
    };
    truncate_chars(&text, 28)
}

fn debug_line(slot: &str, value: &serde_json::Value) -> String {
    let mut parts = Vec::new();
    if let Some(obj) = value.as_object() {
        for (k, v) in obj {
            parts.push(format!("{k}={}", format_debug_value(v)));
        }
    }
    if parts.is_empty() {
        format!("{slot} {}", format_debug_value(value))
    } else {
        format!("{slot} {}", parts.join(" "))
    }
}

/// Monochrome tape gauge: `[██████····]`. Filled cells use `fill_style`,
/// empty cells use the faintest phosphor step.
fn tape(value: f64, max: f64, width: usize, fill_style: Style) -> Vec<Span<'static>> {
    let fraction = if max > 0.0 && value.is_finite() {
        (value / max).clamp(0.0, 1.0)
    } else {
        0.0
    };
    let filled = (fraction * width as f64).round() as usize;
    let filled = filled.min(width);
    let mut spans = vec![Span::styled("[", theme::dim())];
    if filled > 0 {
        spans.push(Span::styled("█".repeat(filled), fill_style));
    }
    if filled < width {
        spans.push(Span::styled("·".repeat(width - filled), theme::faint()));
    }
    spans.push(Span::styled("]", theme::dim()));
    spans
}

fn label(text: &str) -> Span<'static> {
    Span::styled(text.to_string(), theme::dim())
}

fn reading(text: String) -> Span<'static> {
    Span::styled(text, theme::bold_primary())
}

pub fn render_bus(f: &mut Frame, area: Rect, sim: &Simulation) {
    let ok_count = sim
        .bus
        .modules
        .iter()
        .filter(|m| m.status == ModuleStatus::Ok)
        .count();
    let avg_us = sim.bus.current_avg_latency_us();
    let title = format!(
        " AVIONICS BUS // {}/{} NOMINAL // {:.0} µs ",
        ok_count,
        sim.bus.modules.len(),
        avg_us
    );
    let block = Block::default()
        .borders(Borders::ALL)
        .border_type(BorderType::Plain)
        .border_style(theme::dim())
        .title(Span::styled(title, theme::bold_primary()));

    let inner_width = area.width.saturating_sub(2) as usize;
    let path_width = inner_width.saturating_sub(11 + 10 + 8).clamp(8, 34);
    let mut lines: Vec<Line> = Vec::new();
    lines.push(Line::from(Span::styled(
        format!(
            "{:<10} {:<pw$} {:<10} {:>7}",
            "SLOT",
            "MODULE",
            "STATUS",
            "µs",
            pw = path_width
        ),
        theme::dim(),
    )));
    lines.push(Line::from(Span::styled(
        "─".repeat(inner_width.min(64)),
        theme::faint(),
    )));
    for module in &sim.bus.modules {
        let (badge_style, path_style) = match module.status {
            ModuleStatus::Ok => (theme::primary(), theme::secondary()),
            ModuleStatus::Idle => (theme::dim(), theme::dim()),
            ModuleStatus::Fault | ModuleStatus::Timeout => (theme::fault(), theme::secondary()),
        };
        let badge = module.status.badge();
        let row = Line::from(vec![
            Span::styled(
                format!("{:<10}", truncate_chars(module.slot.name(), 10)),
                theme::primary(),
            ),
            Span::raw(" "),
            Span::styled(
                format!(
                    "{:<pw$}",
                    truncate_chars(&module.display_path, path_width),
                    pw = path_width
                ),
                path_style,
            ),
            Span::raw(" "),
            Span::styled(
                format!("{badge:<10}"),
                badge_style.add_modifier(Modifier::BOLD),
            ),
            Span::raw(" "),
            Span::styled(
                format!("{:>7.0}", module.avg_latency_us()),
                if module.status == ModuleStatus::Ok {
                    theme::primary()
                } else {
                    theme::dim()
                },
            ),
        ]);
        lines.push(row);
    }
    if lines.len() <= 2 {
        lines.push(Line::from(Span::styled(
            "NO AVIONICS SLOTS CONFIGURED",
            theme::dim(),
        )));
    }
    if let Some(last_error) = sim
        .bus
        .modules
        .iter()
        .find_map(|m| m.last_error.as_ref().map(|e| (m.slot.name(), e)))
    {
        if (lines.len() as u16) + 2 < area.height {
            lines.push(Line::from(Span::styled(
                format!(
                    "! {}: {}",
                    last_error.0.to_uppercase(),
                    truncate_chars(last_error.1, 120)
                ),
                theme::warning(),
            )));
        }
    }

    let paragraph = Paragraph::new(lines)
        .block(block)
        .style(theme::panel_bg())
        .wrap(Wrap { trim: false });
    f.render_widget(paragraph, area);
}

fn debrief_lines(score: &Scorecard) -> Vec<Line<'static>> {
    let verdict = if score.passed { " PASS " } else { " FAIL " };
    let mut lines = vec![
        Line::from(Span::styled(
            "─ DEBRIEF ─────────────────────────",
            theme::faint(),
        )),
        Line::from(vec![
            Span::styled(verdict, theme::inverse()),
            Span::styled(
                format!(
                    " {} // SEED {} // {:.2}s",
                    score.tier.as_str(),
                    score.seed,
                    score.flight_time_s
                ),
                theme::bold_primary(),
            ),
        ]),
        Line::from(Span::styled(
            format!(
                "CEP {:.2}m  MACH {:.2}/{:.2}  PEAK G {:.1}  FUEL {:.0}%  {:.0}µs",
                score.miss_distance_m,
                score.impact_mach,
                score.peak_mach,
                score.peak_g,
                score.fuel_remaining_pct,
                score.avg_latency_us
            ),
            theme::primary(),
        )),
    ];
    for criterion in &score.criteria {
        let (badge, style) = if criterion.passed {
            ("[OK]  ", theme::primary())
        } else {
            ("[FAIL]", theme::fault())
        };
        lines.push(Line::from(vec![
            Span::styled(badge, style),
            Span::raw(" "),
            Span::styled(format!("{:<17} ", criterion.name), theme::primary()),
            Span::styled(criterion.detail.clone(), theme::dim()),
        ]));
    }
    lines
}

fn log_style(kind: LogKind) -> (Span<'static>, Style) {
    match kind {
        LogKind::Info => (Span::styled("INF", theme::dim()), theme::dim()),
        LogKind::Event => (Span::styled("EVT", theme::bold_primary()), theme::primary()),
        LogKind::Warn => (Span::styled("WRN", theme::warning()), theme::warning()),
        LogKind::Fault => (Span::styled("FLT", theme::fault()), theme::warning()),
        LogKind::Debug => (Span::styled("DBG", theme::debug()), theme::debug()),
    }
}

pub fn render_telemetry(f: &mut Frame, area: Rect, sim: &Simulation, ui: &UiState) {
    let replay = replay_index(sim, ui);
    let frame = replay.and_then(|idx| sim.history.get(idx));
    let pos = frame.map(|f| f.pos).unwrap_or(sim.state.pos);
    let vel = frame.map(|f| f.vel).unwrap_or(sim.state.vel);
    let attitude = frame.map(|f| f.attitude).unwrap_or(sim.state.attitude);
    let angular_vel = frame
        .map(|f| f.angular_vel)
        .unwrap_or(sim.state.angular_vel);
    let mach = frame.map(|f| f.mach).unwrap_or(sim.state.mach);
    let agl = frame.map(|f| f.agl).unwrap_or(sim.state.agl);
    let dynamic_pressure = frame
        .map(|f| f.dynamic_pressure)
        .unwrap_or(sim.state.dynamic_pressure);
    let skin_temp = frame
        .map(|f| f.skin_temp_c)
        .unwrap_or(sim.state.skin_temp_c);
    let g_load = frame.map(|f| f.g_load).unwrap_or(sim.state.g_load);
    let fuel = frame
        .map(|f| f.fuel_fraction)
        .unwrap_or_else(|| sim.state.fuel_fraction());
    let throttle = frame.map(|f| f.throttle).unwrap_or(sim.state.throttle);
    let range_m = frame
        .map(|f| f.target_range_m)
        .unwrap_or_else(|| sim.target_range_m());
    let closing_mach = frame
        .map(|f| f.closing_mach)
        .unwrap_or_else(|| sim.closing_mach());
    let target_pos = frame
        .map(|f| f.target_pos)
        .unwrap_or(sim.mission.target.pos);
    let target_vel = frame
        .map(|f| f.target_vel)
        .unwrap_or(sim.mission.target.vel);
    let time = frame.map(|f| f.time).unwrap_or(sim.state.time);
    let phase = frame.map(|f| f.phase).unwrap_or(sim.state.phase);
    let tick = frame.map(|f| f.tick).unwrap_or(sim.state.tick);

    let block = Block::default()
        .borders(Borders::ALL)
        .border_type(BorderType::Plain)
        .border_style(theme::dim())
        .title(Span::styled(" TELEMETRY & BUS LOG ", theme::bold_primary()));

    let mut lines: Vec<Line> = Vec::new();
    let (mode_tag, mode_style) = if let Some(idx) = replay {
        (
            format!(" REPLAY {}/{} ", idx + 1, sim.history.len()),
            theme::inverse(),
        )
    } else if ui.paused {
        (" PAUSED ".to_string(), theme::inverse())
    } else if sim.status == FlightStatus::Flying {
        (" LIVE ".to_string(), theme::inverse())
    } else {
        match sim.status {
            FlightStatus::Ready => (" READY ".to_string(), theme::primary()),
            FlightStatus::Finished => (" DEBRIEF ".to_string(), theme::primary()),
            FlightStatus::Flying => (" LIVE ".to_string(), theme::inverse()),
        }
    };

    // State strip: mode annunciator, phase, mission clock.
    lines.push(Line::from(vec![
        Span::styled(mode_tag, mode_style.add_modifier(Modifier::BOLD)),
        Span::raw(" "),
        label("PHASE "),
        reading(phase.as_str().to_string()),
        label("  T+"),
        reading(format!("{time:>6.2}s")),
        label("  TICK "),
        Span::styled(format!("{tick}"), theme::secondary()),
    ]));

    // Primary airframe readouts with tape gauges.
    let mut mach_line = vec![label("MACH "), reading(format!("{mach:>5.2} "))];
    mach_line.extend(tape(mach, 4.5, 12, theme::primary()));
    mach_line.push(label("  PEAK "));
    mach_line.push(reading(format!("{:.2}", sim.state.peak_mach)));
    lines.push(Line::from(mach_line));

    lines.push(Line::from(vec![
        label("ALT "),
        reading(format!("{:>7.1}m", pos[2])),
        label("  AGL "),
        reading(format!("{:>6.1}m", agl)),
        label("  RNG "),
        reading(format!("{:>5.2}km", range_m / 1000.0)),
    ]));

    lines.push(Line::from(vec![
        label("Q "),
        reading(format!("{:>7.1} kPa", dynamic_pressure / 1000.0)),
        label("  SKIN "),
        if skin_temp > 560.0 {
            Span::styled(format!("{skin_temp:>4.0}°C!"), theme::warning())
        } else {
            reading(format!("{skin_temp:>4.0}°C "))
        },
        label("  G "),
        reading(format!("{g_load:>5.2}",)),
    ]));

    let mut thrust_line = vec![label("THR "), reading(format!("{throttle:>4.2} "))];
    thrust_line.extend(tape(throttle, 1.0, 12, theme::primary()));
    thrust_line.push(label("  FUEL "));
    thrust_line.push(reading(format!("{:>3.0}% ", fuel * 100.0)));
    thrust_line.extend(tape(fuel, 1.0, 8, theme::primary()));
    lines.push(Line::from(thrust_line));

    lines.push(Line::from(vec![
        label("CLOSING "),
        reading(format!("M {closing_mach:>5.2}",)),
        label("  TGT ALT "),
        reading(format!("{:>6.1}m", target_pos[2])),
        label("  WIND "),
        Span::styled(
            format!("{:.1}m/s", sim.mission.wind.at(time).len()),
            theme::secondary(),
        ),
    ]));

    let detail_level = ui.detail;
    if matches!(
        detail_level,
        TelemetryDetail::Detailed | TelemetryDetail::Debug
    ) {
        lines.push(Line::from(Span::styled("─".repeat(56), theme::faint())));
        lines.push(Line::from(vec![
            label("ATT R"),
            Span::styled(format!("{:+.3}", attitude[0]), theme::secondary()),
            label(" P"),
            Span::styled(format!("{:+.3}", attitude[1]), theme::secondary()),
            label(" Y"),
            Span::styled(format!("{:+.3}", attitude[2]), theme::secondary()),
            label("  RATES "),
            Span::styled(
                format!(
                    "{:+.2} {:+.2} {:+.2}",
                    angular_vel[0], angular_vel[1], angular_vel[2]
                ),
                theme::secondary(),
            ),
        ]));
        lines.push(Line::from(vec![
            label("PEAK M "),
            Span::styled(format!("{:.2}", sim.state.peak_mach), theme::secondary()),
            label("  PEAK G "),
            Span::styled(format!("{:.1}", sim.state.peak_g), theme::secondary()),
            label("  PEAK T "),
            Span::styled(
                format!("{:.0}°C", sim.state.peak_skin_temp_c),
                theme::secondary(),
            ),
        ]));
    }
    if detail_level == TelemetryDetail::Debug {
        lines.push(Line::from(vec![
            label("VEL "),
            Span::styled(
                format!("[{:+.1},{:+.1},{:+.1}]", vel[0], vel[1], vel[2]),
                theme::secondary(),
            ),
            label("  TGT_VEL "),
            Span::styled(
                format!(
                    "[{:+.1},{:+.1},{:+.1}]",
                    target_vel[0], target_vel[1], target_vel[2]
                ),
                theme::secondary(),
            ),
        ]));
    }

    // Debrief scorecard at the end of a flight.
    if let Some(score) = &sim.score {
        if sim.status == FlightStatus::Finished {
            let mut debrief = debrief_lines(score);
            let inner_h = area.height.saturating_sub(2) as usize;
            let room = inner_h.saturating_sub(lines.len() + 2);
            if debrief.len() > room {
                debrief.truncate(room);
            }
            lines.extend(debrief);
        }
    }

    // Live player debug JSON (monochrome: labelled DBG rows in mid green).
    let mut debug_lines: Vec<Line> = Vec::new();
    for module in &sim.bus.modules {
        if let Some(value) = &module.last_debug {
            let max_debug = match detail_level {
                TelemetryDetail::Compact => 1,
                TelemetryDetail::Detailed => 3,
                TelemetryDetail::Debug => usize::MAX,
            };
            if debug_lines.len() < max_debug {
                debug_lines.push(Line::from(vec![
                    Span::styled("DBG ", theme::debug()),
                    Span::styled(debug_line(module.slot.name(), value), theme::secondary()),
                ]));
            }
        }
    }
    lines.extend(debug_lines);

    // Scrolling bus log fills the remaining lines, newest at the bottom.
    let inner_h = area.height.saturating_sub(2) as usize;
    let remaining = inner_h.saturating_sub(lines.len());
    let log_cutoff = frame.map(|f| f.time + 0.005).unwrap_or(f64::INFINITY);
    let logs: Vec<_> = sim
        .logs
        .iter()
        .filter(|entry| entry.time <= log_cutoff)
        .collect();
    let start = logs.len().saturating_sub(remaining);
    for entry in &logs[start..] {
        let (tag, text_style) = log_style(entry.kind);
        lines.push(Line::from(vec![
            Span::styled(format!("{:>6.2} ", entry.time), theme::dim()),
            tag,
            Span::raw(" "),
            Span::styled(entry.text.clone(), text_style),
        ]));
    }
    if lines.len() > inner_h {
        lines.truncate(inner_h);
    }

    let paragraph = Paragraph::new(lines)
        .block(block)
        .style(theme::panel_bg())
        .wrap(Wrap { trim: false });
    f.render_widget(paragraph, area);
}
