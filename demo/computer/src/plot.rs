use std::collections::VecDeque;

use fan_messages::{FAN, Fault};
use ratatui::{
    Frame,
    crossterm::event::{KeyCode, KeyEvent, KeyModifiers},
    layout::{Constraint, Layout},
    style::{Color, Modifier, Style},
    symbols::Marker,
    text::{Line, Span},
    widgets::{Axis, Block, Chart, Dataset, GraphType, LegendPosition, Paragraph},
};
use surf::{
    link::{Answer, Event, Reading},
    watch::Warning,
};

/// Seconds that the plot shows.
const WINDOW: f64 = 30.0;
/// One press of a key changes the limit by this much.
const STEP: f32 = 0.5;

/// What a key asks for.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Action {
    /// Start the fan above this temperature.
    Limit(f32),
    /// Ask for the highest temperature.
    Peak,
    /// Stop the controller.
    Stop,
    /// Leave the program.
    Quit,
}

/// Collects what the controller says, and draws it.
#[derive(Debug, Default)]
pub struct Plot {
    temperature: VecDeque<(f64, f64)>,
    smooth: VecDeque<(f64, f64)>,
    /// As a line, so that one can see when it has changed.
    limits: VecDeque<(f64, f64)>,
    /// `None` until it is known.
    limit: Option<f32>,
    /// `None` until it is known.
    fan: Option<bool>,
    fault: Option<Fault>,
    /// Those that have begun and are not over.
    warnings: Vec<Warning>,
    /// Where the limit will be after all the keys that were pressed.
    wanted: Option<f32>,
    message: String,
}

fn push(line: &mut VecDeque<(f64, f64)>, at: f64, value: f32) {
    line.push_back((at, value.into()));
    while line.front().is_some_and(|(old, _)| *old < at - WINDOW) {
        line.pop_front();
    }
}

impl Plot {
    /// Takes note of what the controller has sent.
    pub fn hear(&mut self, event: &Event<'_>) {
        if let Event::Started { .. } = event {
            // Its clock starts again.
            *self = Self::default();
        }
        if let Some(reading) = FAN.temperature.read(event) {
            push(&mut self.temperature, reading.at, reading.value);
        }
        if let Some(reading) = FAN.smooth.read(event) {
            push(&mut self.smooth, reading.at, reading.value.value);
            if let Some(limit) = self.limit {
                push(&mut self.limits, reading.at, limit);
            }
        }
        if let Some(reading) = FAN.limit.read(event) {
            self.limit = Some(reading.value);
        }
        if let Some(reading) = FAN.on.read(event) {
            self.fan = Some(reading.value);
        }
        if let Some(Reading { value: new, .. }) = FAN.warnings.read(event) {
            let same =
                |w: &Warning| (w.source, w.check, w.number) == (new.source, new.check, new.number);
            self.warnings.retain(|warning| !same(warning));
            if new.active {
                self.warnings.push(new);
            }
        }
        if let Some(reading) = FAN.fault.read(event) {
            self.fault = reading.value;
        }
    }

    /// What a key means.
    pub fn key(&mut self, key: KeyEvent) -> Option<Action> {
        let mut change = |step| {
            let wanted = self.wanted.or(self.limit)? + step;
            self.wanted = Some(wanted);
            Some(Action::Limit(wanted))
        };
        match key.code {
            KeyCode::Up => change(STEP),
            KeyCode::Down => change(-STEP),
            KeyCode::Char('p') => Some(Action::Peak),
            KeyCode::Char('s') => Some(Action::Stop),
            KeyCode::Char('q') | KeyCode::Esc => Some(Action::Quit),
            KeyCode::Char('c') if key.modifiers.contains(KeyModifiers::CONTROL) => {
                Some(Action::Quit)
            }
            _ => None,
        }
    }

    /// Shows a line of text until the next one.
    pub fn say(&mut self, text: String) {
        self.message = text;
        // Go by what the controller says again, in case it did not accept the limit.
        self.wanted = None;
    }

    /// Shows the answer to [`Action::Peak`].
    pub fn peak(&mut self, answer: &Answer<Option<f32>>) {
        self.message = match answer {
            Answer::Done(Some(peak)) => format!("highest since the last time: {peak:.1} C"),
            Answer::Done(None) => "nothing measured since the last time".into(),
            other => format!("peak: {other}"),
        };
    }

    /// Draws everything.
    pub fn draw(&self, frame: &mut Frame<'_>) {
        let line = Constraint::Length(1);
        let rows = [Constraint::Min(8), line, line, line];
        let [chart, status, trouble, keys] = Layout::vertical(rows).areas(frame.area());
        self.chart(frame, chart);
        frame.render_widget(self.status(), status);
        frame.render_widget(self.trouble(), trouble);
        let help = " up/down: limit   p: peak   s: stop   q: quit";
        frame.render_widget(Paragraph::new(help).style(Color::DarkGray), keys);
    }

    fn chart(&self, frame: &mut Frame<'_>, area: ratatui::layout::Rect) {
        let lines = [&self.temperature, &self.smooth, &self.limits];
        let points = || lines.iter().flat_map(|line| line.iter());
        let end = points().map(|(at, _)| *at).fold(WINDOW, f64::max);
        let start = end - WINDOW;
        // Whole steps of 5 degrees, so that the axis does not move all the time.
        let low = points().map(|(_, y)| *y).fold(20.0, f64::min);
        let high = points().map(|(_, y)| *y).fold(30.0, f64::max);
        let (low, high) = ((low / 5.0).floor() * 5.0, (high / 5.0).ceil() * 5.0);

        let [temperature, smooth, limit] = lines.map(|line| {
            let points = line.iter().copied();
            points.collect::<Vec<_>>()
        });
        let line = |name, points, color, marker, graph| {
            Dataset::default()
                .name(name)
                .data(points)
                .marker(marker)
                .graph_type(graph)
                .style(Style::new().fg(color))
        };
        let (dots, lines) = (GraphType::Scatter, GraphType::Line);
        let datasets = vec![
            line("limit", &limit, Color::Red, Marker::Braille, lines),
            line(
                "readings",
                &temperature,
                Color::DarkGray,
                Marker::Braille,
                dots,
            ),
            line("average", &smooth, Color::Cyan, Marker::Braille, lines),
        ];
        let label = |value: f64| Span::raw(format!("{value:.0}"));
        let time = Axis::default()
            .title("seconds")
            .bounds([start, end])
            .labels([start, f64::midpoint(start, end), end].map(label));
        let degrees = Axis::default()
            .title("C")
            .bounds([low, high])
            .labels([low, f64::midpoint(low, high), high].map(|v| Span::raw(format!("{v:.1}"))));
        let chart = Chart::new(datasets)
            .block(Block::bordered().title(" fan controller "))
            .legend_position(Some(LegendPosition::BottomLeft))
            .hidden_legend_constraints((Constraint::Percentage(50), Constraint::Percentage(50)))
            .x_axis(time)
            .y_axis(degrees);
        frame.render_widget(chart, area);
    }

    fn status(&self) -> Line<'_> {
        let bold = |color| Style::new().fg(color).add_modifier(Modifier::BOLD);
        let fan = match self.fan {
            Some(true) => Span::styled(" fan ON ", bold(Color::Green)),
            Some(false) => Span::styled(" fan OFF ", bold(Color::Gray)),
            None => Span::raw(" fan ? "),
        };
        let mut line = Line::from(vec![fan]);
        if let Some((_, value)) = self.smooth.back() {
            line.push_span(format!("  {value:.1} C"));
        }
        if let Some(limit) = self.limit {
            line.push_span(format!("  starts above {limit:.1} C"));
        }
        if !self.message.is_empty() {
            line.push_span(Span::styled(format!("  {}", self.message), Color::Yellow));
        }
        line
    }

    /// Has a line of its own, so that nothing pushes it out of a narrow window.
    fn trouble(&self) -> Line<'_> {
        let bold = |color| Style::new().fg(color).add_modifier(Modifier::BOLD);
        let mut line = Line::default();
        if let Some(fault) = self.fault {
            line.push_span(Span::styled(
                format!(" FAULT: {fault:?} "),
                bold(Color::Red),
            ));
        }
        for warning in &self.warnings {
            let text = format!(" WARNING: {} {:?} ", warning.source, warning.check);
            line.push_span(Span::styled(text, bold(Color::Yellow)));
        }
        line
    }
}
