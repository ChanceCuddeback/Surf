//! What the plotter shows, without a terminal and without a controller.

use std::pin::pin;

use embassy_time::Instant;
use fan_computer::{Action, Plot};
use fan_messages::{FAN, Fault};
use ratatui::{
    Terminal,
    backend::TestBackend,
    crossterm::event::{KeyCode, KeyEvent, KeyModifiers},
};
use surf::{
    Sample, Uncertain,
    link::{Answer, Link, Receiver, Refusal, Setting, State},
    replay::run_until_stalled,
    watch::{Checks, Monitor},
};

/// Lets a plot hear a controller that has run for a minute. The temperature rises from 20 to 32
/// degrees.
fn hear(plot: &mut Plot, fault: bool) {
    let link: &'static Link<65_536> = Box::leak(Box::new(Link::new(1)));
    let (temperature, smooth) = (link.tx(FAN.temperature), link.tx(FAN.smooth));
    let on = link.show(FAN.on, Box::leak(Box::new(State::new(false))));
    link.rx(FAN.limit, Box::leak(Box::new(Setting::<_>::new(27.0))));
    let halted = link.show(FAN.fault, Box::leak(Box::new(State::new(None))));
    for i in 0..=600_u16 {
        let at = Instant::from_millis(u64::from(i) * 100);
        let value = 20.0 + f32::from(i) / 50.0;
        temperature.send(&Sample::new(at, value));
        smooth.send(&Sample::new(at, Uncertain { value, sigma: 0.5 }));
        if on.get().value != (value > 27.0) {
            on.update(&Sample::new(at, value > 27.0));
        }
    }
    if fault {
        halted.update(&Sample::new(
            Instant::from_secs(61),
            Some(Fault::NoTemperature),
        ));
    }
    // One that is over, and one that is not.
    let checks = Checks::new().range(0.0, 31.0).jump(3.0).calm(1);
    let mut monitor = Monitor::<f32>::new("thermometer", checks);
    let warnings = link.tx(FAN.warnings);
    for value in [20.0, 25.0, 26.0, 32.0, 33.0] {
        let sample = Sample::new(Instant::from_secs(60), value);
        monitor.check(&sample, |warning| warnings.send(&warning));
    }
    let mut bytes: Vec<u8> = vec![];
    let _ = run_until_stalled(pin!(link.run(&mut bytes)));
    Receiver::new().feed(&bytes, |event| plot.hear(&event));
}

/// The screen as text, line by line.
fn screen(plot: &Plot, width: u16, height: u16) -> Vec<String> {
    let mut terminal = Terminal::new(TestBackend::new(width, height)).unwrap();
    terminal.draw(|frame| plot.draw(frame)).unwrap();
    let cells = terminal.backend().buffer().content();
    let lines = cells.chunks(width.into());
    lines
        .map(|line| line.iter().map(ratatui::buffer::Cell::symbol).collect())
        .collect()
}

fn press(plot: &mut Plot, code: KeyCode) -> Option<Action> {
    plot.key(KeyEvent::new(code, KeyModifiers::NONE))
}

#[test]
fn everything_is_on_the_screen() {
    let mut plot = Plot::default();
    assert!(screen(&plot, 80, 20)[17].contains("fan ?"));
    hear(&mut plot, false);
    let lines = screen(&plot, 80, 20);
    assert!(lines[17].contains("fan ON") && !lines[18].contains("FAULT"));
    assert!(
        lines[17].contains("32.0 C  starts above 27.0 C"),
        "{}",
        lines[17]
    );
    // The jump is over, and the range is not.
    let warnings = "WARNING: thermometer Range";
    assert!(screen(&plot, 80, 20)[18].contains(warnings));
    assert!(!screen(&plot, 80, 20)[18].contains("Jump"));
    // The last 30 seconds, with whole steps of 5 degrees.
    assert!(
        lines[15].contains("30") && lines[15].contains("60"),
        "{lines:#?}"
    );
    assert!(lines[1].contains("35.0"));
    // The line rises: dots at the bottom left, and at the top right.
    let dots = |line: &String, from: usize, to: usize| {
        let mut cells = line.chars().skip(from).take(to - from);
        cells.any(|c| ('\u{2801}'..='\u{28FF}').contains(&c))
    };
    let first = |from, to| lines.iter().position(|line| dots(line, from, to)).unwrap();
    assert!(first(65, 79) + 2 < first(8, 20), "{lines:#?}");

    hear(&mut plot, true);
    assert!(screen(&plot, 80, 20)[18].contains("FAULT: NoTemperature"));
}

#[test]
fn it_fits_into_any_window() {
    let mut plot = Plot::default();
    hear(&mut plot, true);
    for (width, height) in [(1, 1), (5, 3), (20, 10), (300, 100)] {
        screen(&plot, width, height);
    }
}

#[test]
fn keys_change_the_limit_step_by_step() {
    let mut plot = Plot::default();
    // Nobody knows the limit yet.
    assert_eq!(press(&mut plot, KeyCode::Up), None);
    hear(&mut plot, false);
    // Faster than the controller answers.
    assert_eq!(press(&mut plot, KeyCode::Up), Some(Action::Limit(27.5)));
    assert_eq!(press(&mut plot, KeyCode::Up), Some(Action::Limit(28.0)));
    assert_eq!(press(&mut plot, KeyCode::Down), Some(Action::Limit(27.5)));
    // It did not accept that, so continue from what it really uses.
    plot.say("limit: not done".into());
    assert_eq!(press(&mut plot, KeyCode::Down), Some(Action::Limit(26.5)));

    assert_eq!(press(&mut plot, KeyCode::Char('p')), Some(Action::Peak));
    assert_eq!(press(&mut plot, KeyCode::Char('s')), Some(Action::Stop));
    assert_eq!(press(&mut plot, KeyCode::Char('q')), Some(Action::Quit));
    assert_eq!(press(&mut plot, KeyCode::Char('c')), None);
    let interrupt = KeyEvent::new(KeyCode::Char('c'), KeyModifiers::CONTROL);
    assert_eq!(plot.key(interrupt), Some(Action::Quit));
}

#[test]
fn answers_are_shown() {
    let mut plot = Plot::default();
    let mut shows = |answer: Answer<Option<f32>>, text: &str| {
        plot.peak(&answer);
        let line = screen(&plot, 120, 20)[17].clone();
        assert!(line.contains(text), "{line}");
    };
    shows(Answer::Done(Some(31.25)), "31.2 C");
    shows(Answer::Done(None), "nothing measured");
    shows(
        Answer::Refused(Refusal::TooLate),
        "not done, because the time limit was over",
    );
}
