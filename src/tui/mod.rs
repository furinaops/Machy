//! Four-pane tactical radar console: radar, elevation, bus table, telemetry.

pub mod radar_widget;
pub mod telemetry_widget;
pub mod terrain_widget;
pub mod theme;

use ratatui::layout::{Constraint, Direction, Layout};
use ratatui::style::{Modifier, Style};
use ratatui::text::{Line, Span};
use ratatui::widgets::Paragraph;
use ratatui::Frame;

use crate::model::FlightStatus;
use crate::sim::Simulation;
use crate::tui::radar_widget::RadarSettings;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum TelemetryDetail {
    Compact,
    Detailed,
    Debug,
}

impl TelemetryDetail {
    pub fn next(self) -> Self {
        match self {
            TelemetryDetail::Compact => TelemetryDetail::Detailed,
            TelemetryDetail::Detailed => TelemetryDetail::Debug,
            TelemetryDetail::Debug => TelemetryDetail::Compact,
        }
    }

    pub fn label(self) -> &'static str {
        match self {
            TelemetryDetail::Compact => "COMPACT",
            TelemetryDetail::Detailed => "DETAILED",
            TelemetryDetail::Debug => "DEBUG",
        }
    }
}

/// UI-only state layered over the deterministic simulation.
#[derive(Clone, Debug)]
pub struct UiState {
    pub paused: bool,
    pub replay_index: Option<usize>,
    pub detail: TelemetryDetail,
    pub radar: RadarSettings,
}

impl Default for UiState {
    fn default() -> Self {
        Self {
            paused: false,
            replay_index: None,
            detail: TelemetryDetail::Compact,
            radar: RadarSettings::default(),
        }
    }
}

impl UiState {
    pub fn reset_transport(&mut self) {
        self.paused = false;
        self.replay_index = None;
    }

    pub fn cycle_detail(&mut self) {
        self.detail = self.detail.next();
    }

    pub fn toggle_pause(&mut self) {
        self.paused = !self.paused;
        if !self.paused {
            self.replay_index = None;
        }
    }

    pub fn scrub_back(&mut self, sim: &Simulation) {
        if sim.history.is_empty() {
            return;
        }
        self.paused = true;
        let last = sim.history.len() - 1;
        let current = self.replay_index.unwrap_or(last);
        self.replay_index = Some(current.saturating_sub(10).min(last));
    }

    pub fn scrub_forward(&mut self, sim: &Simulation) {
        let Some(current) = self.replay_index else {
            if sim.history.is_empty() {
                return;
            }
            self.replay_index = Some(sim.history.len() - 1);
            return;
        };
        if sim.history.is_empty() {
            self.replay_index = None;
            return;
        }
        let last = sim.history.len() - 1;
        if current >= last.saturating_sub(10) {
            self.replay_index = None;
            self.paused = false;
        } else {
            self.replay_index = Some((current + 10).min(last));
        }
    }

    pub fn status_text(&self, sim: &Simulation) -> String {
        if let Some(idx) = replay_index(sim, self) {
            return format!("REPLAY {}/{}", idx + 1, sim.history.len());
        }
        if self.paused {
            return "PAUSED".to_string();
        }
        match sim.status {
            FlightStatus::Ready => "READY".to_string(),
            FlightStatus::Flying => "LIVE".to_string(),
            FlightStatus::Finished => "DEBRIEF".to_string(),
        }
    }
}

pub fn replay_index(sim: &Simulation, ui: &UiState) -> Option<usize> {
    let idx = ui.replay_index?;
    if sim.history.is_empty() {
        None
    } else {
        Some(idx.min(sim.history.len() - 1))
    }
}

pub fn render(f: &mut Frame, sim: &Simulation, ui: &UiState) {
    let area = f.area();
    let outer = Layout::default()
        .direction(Direction::Vertical)
        .constraints([
            Constraint::Length(1),
            Constraint::Min(8),
            Constraint::Length(1),
        ])
        .split(area);
    let header = outer[0];
    let body = outer[1];
    let footer = outer[2];

    render_header(f, header, sim, ui);

    let columns = Layout::default()
        .direction(Direction::Horizontal)
        .constraints([Constraint::Percentage(55), Constraint::Percentage(45)])
        .split(body);
    let left = Layout::default()
        .direction(Direction::Vertical)
        .constraints([Constraint::Percentage(60), Constraint::Percentage(40)])
        .split(columns[0]);
    let right = Layout::default()
        .direction(Direction::Vertical)
        .constraints([Constraint::Percentage(45), Constraint::Percentage(55)])
        .split(columns[1]);

    radar_widget::render(f, left[0], sim, ui, ui.radar);
    terrain_widget::render(f, left[1], sim, ui);
    telemetry_widget::render_bus(f, right[0], sim);
    telemetry_widget::render_telemetry(f, right[1], sim, ui);

    render_footer(f, footer, sim, ui);
}

fn render_header(f: &mut Frame, area: ratatui::layout::Rect, sim: &Simulation, ui: &UiState) {
    let status = ui.status_text(sim);
    let right_width = (status.chars().count() + 2 + ui.detail.label().chars().count() + 6) as u16;
    let right_width = right_width.min(area.width);
    let chunks = Layout::default()
        .direction(Direction::Horizontal)
        .constraints([Constraint::Min(0), Constraint::Length(right_width)])
        .split(area);

    let left_spans = vec![
        Span::styled(" MACH-BUS ", theme::inverse()),
        Span::styled(
            " TACTICAL AVIONICS CONSOLE ",
            theme::bold_primary().add_modifier(Modifier::BOLD),
        ),
        Span::styled(
            format!("// {} // SEED {} // ", sim.tier.as_str(), sim.seed),
            theme::secondary(),
        ),
        Span::styled(
            format!("T+{:05.2}s // TICK {:06}", sim.state.time, sim.state.tick),
            theme::dim(),
        ),
    ];
    f.render_widget(
        Paragraph::new(Line::from(left_spans)).style(theme::panel_bg()),
        chunks[0],
    );

    let status_style = match ui.status_text(sim).as_str() {
        "LIVE" | "PAUSED" => theme::inverse(),
        text if text.starts_with("REPLAY") => theme::inverse(),
        _ => theme::inverse_dim(),
    };
    let right_spans = vec![
        Span::styled(format!(" {status} "), status_style),
        Span::styled(
            format!(" TLM {}", ui.detail.label()),
            Style::default().fg(theme::MID).add_modifier(Modifier::BOLD),
        ),
        Span::raw(" "),
    ];
    f.render_widget(
        Paragraph::new(Line::from(right_spans)).style(theme::panel_bg()),
        chunks[1],
    );
}

fn render_footer(f: &mut Frame, area: ratatui::layout::Rect, sim: &Simulation, ui: &UiState) {
    let key =
        |txt: &'static str| Span::styled(txt, theme::secondary().add_modifier(Modifier::BOLD));
    let act = |txt: String| Span::styled(txt, theme::dim());
    let sep = || Span::styled(" │ ", theme::faint());
    let spans = vec![
        Span::raw(" "),
        key("SPACE"),
        act(" launch/abort ".to_string()),
        sep(),
        key("R"),
        act(" reroll/reload ".to_string()),
        sep(),
        key("TAB"),
        act(" tier ".to_string()),
        sep(),
        key("1"),
        act(" detail ".to_string()),
        Span::styled(format!("[{}]", ui.detail.label()), theme::primary()),
        act(" ".to_string()),
        sep(),
        key("2"),
        act(" pause ".to_string()),
        sep(),
        key("3"),
        Span::styled("/", theme::faint()),
        key("4"),
        act(" scrub replay ".to_string()),
        sep(),
        key("Q"),
        act(format!(
            " quit // {} slots // {} ",
            sim.bus.modules.len(),
            ui.status_text(sim)
        )),
    ];
    f.render_widget(
        Paragraph::new(Line::from(spans)).style(theme::panel_bg()),
        area,
    );
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::config::Config;
    use crate::model::Tier;
    use ratatui::backend::TestBackend;
    use ratatui::Terminal;

    fn screen_text(terminal: &Terminal<TestBackend>) -> String {
        let buffer = terminal.backend().buffer();
        let width = buffer.area.width as usize;
        let mut out = String::new();
        for (i, cell) in buffer.content().iter().enumerate() {
            if i > 0 && i % width == 0 {
                out.push('\n');
            }
            out.push_str(cell.symbol());
        }
        out
    }

    #[test]
    fn four_pane_dashboard_renders_all_panes_and_debrief() {
        let mut sim = Simulation::new(Config::default(), Tier::Easy, 8492, true).unwrap();
        let mut ui = UiState::default();
        let mut terminal = Terminal::new(TestBackend::new(140, 44)).unwrap();
        terminal.draw(|f| render(f, &sim, &ui)).unwrap();
        let text = screen_text(&terminal);
        assert!(text.contains("RADAR"));
        assert!(text.contains("ELEVATION"));
        assert!(text.contains("AVIONICS BUS"));
        assert!(text.contains("TELEMETRY & BUS LOG"));
        assert!(text.contains("SPACE launch/abort"));

        sim.launch();
        for _ in 0..600 {
            sim.step_tick();
        }
        terminal.draw(|f| render(f, &sim, &ui)).unwrap();
        let text = screen_text(&terminal);
        assert!(text.contains("OK"), "expected live bus status: {text}");
        assert!(text.contains("LIVE"));
        assert!(text.contains("TGT"));

        ui.cycle_detail();
        ui.toggle_pause();
        ui.scrub_back(&sim);
        terminal.draw(|f| render(f, &sim, &ui)).unwrap();
        let text = screen_text(&terminal);
        assert!(text.contains("REPLAY"));
    }
}
