//! What gets drawn for each kind of value, without opening a window.

use std::pin::pin;

use crabsurf_view::{Canvas, Image, Painter};
use embassy_time::{Duration, Instant};
use robot::{Scanner, Twist};
use skeg::{
    health::{Condition, Report},
    kalman::{Estimate, Fused, Verdict},
};
use surf::{
    Sample, Uncertain,
    camera::{Pixels, Shot, Strip},
    lidar::{Beam, Cloud, Pose, Scan},
    link::{Event, Link, Receiver, Setting, State},
    nalgebra::{Isometry3, Matrix2, Translation3, UnitQuaternion, Vector2, Vector3},
    ops::Crossing,
    pack::{Batch, Block},
    postcard_schema::Schema,
    replay::run_until_stalled,
    serde::Serialize,
};

#[derive(Debug, Clone, PartialEq)]
enum Drawn {
    Time(f64),
    Number(String, f64),
    List(String, usize),
    Points(String, Vec<[f32; 3]>, Option<Vec<f32>>),
    Pose(String, [f64; 3], f64),
    Image(String, Image),
    Text(String, String, bool),
    Restart,
}

#[derive(Default)]
struct Paper(Vec<Drawn>);

impl Canvas for Paper {
    fn time(&mut self, seconds: f64) {
        self.0.push(Drawn::Time(seconds));
    }

    fn number(&mut self, path: &str, value: f64) {
        self.0.push(Drawn::Number(path.into(), value));
    }

    fn list(&mut self, path: &str, values: &[f64]) {
        self.0.push(Drawn::List(path.into(), values.len()));
    }

    fn points(&mut self, path: &str, points: &[[f32; 3]], brightness: Option<&[f32]>) {
        let brightness = brightness.map(<[f32]>::to_vec);
        self.0
            .push(Drawn::Points(path.into(), points.to_vec(), brightness));
    }

    fn pose(&mut self, path: &str, pose: &Isometry3<f64>) {
        let position = pose.translation.vector.into();
        self.0
            .push(Drawn::Pose(path.into(), position, pose.rotation.angle()));
    }

    fn image(&mut self, path: &str, image: Image) {
        self.0.push(Drawn::Image(path.into(), image));
    }

    fn text(&mut self, path: &str, text: &str, alarm: bool) {
        self.0.push(Drawn::Text(path.into(), text.into(), alarm));
    }

    fn restart(&mut self) {
        self.0.push(Drawn::Restart);
    }
}

fn number(path: &str, value: f64) -> Drawn {
    Drawn::Number(path.into(), value)
}

fn text(path: &str, text: &str, alarm: bool) -> Drawn {
    Drawn::Text(path.into(), text.into(), alarm)
}

/// Draws the values one second apart, starting at one second, and leaves out the times.
fn draw<T: Serialize + Schema>(values: impl IntoIterator<Item = T>) -> Vec<Drawn> {
    let mut painter = Painter::new(Paper::default());
    let sample = |(i, value)| Sample::new(Instant::from_secs(i), value);
    painter.samples("x", (1..).zip(values).map(sample)).unwrap();
    let drawn = painter.finish().0;
    let times = drawn.iter().filter(|d| matches!(d, Drawn::Time(_)));
    assert!(
        times.eq((1..)
            .map(|i| Drawn::Time(f64::from(i)))
            .take(times_in(&drawn))
            .collect::<Vec<_>>()
            .iter())
    );
    drawn
        .into_iter()
        .filter(|d| !matches!(d, Drawn::Time(_)))
        .collect()
}

fn times_in(drawn: &[Drawn]) -> usize {
    drawn.iter().filter(|d| matches!(d, Drawn::Time(_))).count()
}

#[test]
fn uncertain_values_get_a_band() {
    let expected = [
        number("x/value", 5.0),
        number("x/high", 6.0),
        number("x/low", 4.0),
    ];
    assert_eq!(
        draw([Uncertain {
            value: 5.0_f32,
            sigma: 0.5
        }]),
        expected
    );
}

#[test]
fn filters_show_their_state_and_every_sensor() {
    let estimate = Estimate::new(Vector2::new(1.0, 2.0), Matrix2::new(4.0, 0.5, 0.5, 0.25));
    let verdict = Verdict {
        sensor: 1,
        accepted: false,
        surprise: 9.0,
        lean: 3.0,
        values: 1,
    };
    let expected = [
        number("x/estimate/0/value", 1.0),
        number("x/estimate/0/high", 5.0),
        number("x/estimate/0/low", -3.0),
        number("x/estimate/1/value", 2.0),
        number("x/estimate/1/high", 3.0),
        number("x/estimate/1/low", 1.0),
        number("x/verdict/sensor_1/surprise", 9.0),
        number("x/verdict/sensor_1/lean", 3.0),
        text("x/verdict/sensor_1", "rejected", true),
    ];
    assert_eq!(draw([Fused { estimate, verdict }]), expected);
}

#[test]
fn bad_news_stands_out() {
    let report = |status| Report { sensor: 2, status };
    let expected = [
        text("x", "sensor 2: Healthy", false),
        text("x", "sensor 2: High", true),
    ];
    assert_eq!(
        draw([report(Condition::Healthy), report(Condition::High)]),
        expected
    );
}

#[test]
fn choices_are_shown_when_they_change() {
    let (up, down) = (Crossing::Rising, Crossing::Falling);
    let expected = ["Rising", "Falling", "Rising"].map(|t| text("x", t, false));
    assert_eq!(draw([up, up, up, down, up]), expected);
}

#[test]
fn unknown_types_are_taken_apart() {
    #[derive(Serialize, Schema)]
    #[serde(crate = "surf::serde")]
    struct Mine {
        speed: f32,
        on: bool,
        axes: [i16; 3],
        spectrum: [u8; 20],
        note: &'static str,
    }
    let mine = Mine {
        speed: 1.5,
        on: true,
        axes: [1, -2, 3],
        spectrum: [0; 20],
        note: "hi",
    };
    let expected = [
        number("x/speed", 1.5),
        number("x/on", 1.0),
        number("x/axes/0", 1.0),
        number("x/axes/1", -2.0),
        number("x/axes/2", 3.0),
        Drawn::List("x/spectrum".into(), 20),
        text("x/note", "hi", false),
    ];
    assert_eq!(draw([mine]), expected);
}

#[test]
fn batches_are_spread_over_time_in_real_units() {
    let mut batch = Batch::<[i16; 2], 4>::new(0.5);
    batch.push(Duration::from_ticks(0), [2, 4]);
    batch.push(Duration::from_millis(250), [6, -8]);
    let mut painter = Painter::new(Paper::default());
    painter
        .samples("x", [Sample::new(Instant::from_secs(3), batch)])
        .unwrap();
    let expected = [
        Drawn::Time(3.0),
        Drawn::Time(3.0),
        number("x/0", 1.0),
        number("x/1", 2.0),
        Drawn::Time(3.25),
        number("x/0", 3.0),
        number("x/1", -4.0),
    ];
    assert_eq!(painter.finish().0, expected);

    // Single numbers need no index, and long blocks become one picture.
    let mut batch = Batch::<u8, 4>::new(1.0);
    batch.push(Duration::from_ticks(0), 9);
    let mut painter = Painter::new(Paper::default());
    painter
        .samples("x", [Sample::new(Instant::from_secs(3), batch)])
        .unwrap();
    assert_eq!(painter.finish().0.last(), Some(&number("x", 9.0)));
    let block = Block::<u16, 100>::new(1.0, &[5; 100]).unwrap();
    assert_eq!(draw([block]), [Drawn::List("x".into(), 100)]);
}

#[test]
fn timing_errors_and_odd_names_are_handled() {
    let mut painter = Painter::new(Paper::default());
    let sample = Sample::new(Instant::from_millis(2_500), 7_u8);
    let sample = sample.give_or_take(Duration::from_millis(3));
    painter.samples("left wheel (rpm)", [sample]).unwrap();
    let expected = [
        Drawn::Time(2.5),
        number("left_wheel__rpm_", 7.0),
        number("timing_error_ms/left_wheel__rpm_", 3.0),
    ];
    assert_eq!(painter.finish().0, expected);
}

#[test]
fn trouble_with_the_link_is_shown() {
    let mut painter = Painter::new(Paper::default());
    let mut receiver = Receiver::new();
    // Joining in the middle of a frame is normal, more damage is not.
    receiver.feed(&[5, 5, 5, 0], |event| painter.event(&event));
    receiver.feed(&[5, 5, 5, 0], |event| painter.event(&event));
    painter.event(&Event::Missing(4));
    painter.event(&Event::Dropped(7));
    painter.event(&Event::Started { version: 1 });
    painter.event(&Event::Started { version: 2 });
    let expected = [
        text("link", "a frame was damaged", true),
        text("link", "4 frames got lost", true),
        text(
            "link",
            "the device dropped 7 records, the link is too slow",
            true,
        ),
        Drawn::Time(0.0),
        text("link", "firmware version 1 started", false),
        Drawn::Restart,
        Drawn::Time(0.0),
        text("link", "firmware version 2 started", true),
    ];
    assert_eq!(painter.finish().0, expected);
}

/// Everything a program draws that listens to `link` for a moment.
fn listen(painter: &mut Painter<Paper>, receiver: &mut Receiver, link: &'static Link<2_048>) {
    let mut bytes: Vec<u8> = vec![];
    let _ = run_until_stalled(pin!(link.run(&mut bytes)));
    receiver.feed(&bytes, |event| painter.event(&event));
}

#[test]
fn what_holds_is_drawn_in_steps_and_goes_on() {
    static LINK: Link<2_048> = Link::new(1);
    static ON: State<bool> = State::new(false);
    static LIMIT: Setting<f32> = Setting::new(0.5);
    LINK.show("fan", &ON);
    // The setting may have the same name.
    LINK.rx("fan", &LIMIT);
    let (mut painter, mut receiver) = (Painter::new(Paper::default()), Receiver::new());
    listen(&mut painter, &mut receiver, &LINK);
    listen(&mut painter, &mut receiver, &LINK);
    let at = Instant::now() + Duration::from_secs(5);
    ON.update(&Sample::new(at, true));
    listen(&mut painter, &mut receiver, &LINK);

    let drawn = painter.finish().0;
    let mut lines: Vec<(f64, &str, f64)> = vec![];
    let mut time = 0.0;
    for drawn in &drawn {
        match drawn {
            Drawn::Time(at) => time = *at,
            Drawn::Number(path, value) => lines.push((time, path, *value)),
            _ => {}
        }
    }
    let line = |name| -> Vec<_> { lines.iter().filter(|(_, path, _)| *path == name).collect() };
    let fan = line("fan");
    let values: Vec<_> = fan.iter().map(|(.., value)| *value).collect();
    // The start, a repeat, the end of the old value, and the new one with its repeat.
    assert_eq!(values, [0.0, 0.0, 0.0, 1.0, 1.0]);
    assert!(fan.is_sorted_by(|a, b| a.0 <= b.0));
    let (before, after) = (fan[2].0, fan[3].0);
    assert!(after > before && after - before < 1e-3);
    let limit: Vec<_> = line("settings/fan").iter().map(|line| line.2).collect();
    assert_eq!(limit, [0.5; 3]);
}

/// Drives along an arc in a room of 8 by 6 meters, and measures the distance to its walls.
struct Robot;

impl Robot {
    const MOTION: Twist = Twist {
        forward: 1.5,
        left: 0.0,
        turning: 2.0,
    };

    /// Where it is. The scanner sits 0.2 m further ahead and looks backwards.
    fn pose(at: Instant) -> Isometry3<f32> {
        let driven = Self::MOTION.after(at - Instant::from_secs(1));
        let turned = UnitQuaternion::from_axis_angle(&Vector3::z_axis(), driven.rotation.angle());
        Isometry3::from_parts(driven.translation.vector.push(0.0).into(), turned)
    }

    fn mount() -> Isometry3<f32> {
        let turned = UnitQuaternion::from_axis_angle(&Vector3::z_axis(), std::f32::consts::PI);
        Isometry3::from_parts(Translation3::new(0.2, 0.0, 0.5), turned)
    }

    fn beam(i: u64) -> Sample<Beam> {
        let at = Instant::from_micros(1_000_000 + i * 278);
        let angle = i as f32 / 360.0 * std::f32::consts::TAU;
        let scanner = Self::pose(at) * Self::mount();
        let from = scanner.translation.vector;
        let ray = scanner * Vector3::new(angle.cos(), angle.sin(), 0.0);
        let wall = |at: f32, d: f32, size: f32| (size * d.signum() - at) / d;
        let range = wall(from.x, ray.x, 4.0).min(wall(from.y, ray.y, 3.0));
        let range = (range * 1_000.0).round() as u16;
        Sample::new(at, Beam { range, angle })
    }
}

/// How far the worst point is from the walls of the room.
fn worst(points: &[[f32; 3]]) -> f32 {
    let off = |[x, y, z]: &[f32; 3]| {
        assert!((z - 0.5).abs() < 1e-4, "{z}");
        (x.abs() - 4.0).max(y.abs() - 3.0).abs()
    };
    points.iter().map(off).fold(0.0, f32::max)
}

/// Sends the drive through a link and draws it, with a pose every `ms`.
fn drive(ms: u64) -> Vec<Drawn> {
    use surf::{Ride, link::Link, replay::run_until_stalled};

    let link = Link::<65_536>::new(1);
    let (poses, mount) = (link.tx("robot"), link.tx("robot/mount"));
    let scans = link.tx("robot/mount/lidar").with(Scan::<100>::CODEC);
    let mut scanner = Scanner::<100>::new(0.001);
    mount.send(&Sample::new(
        Instant::from_secs(1),
        Pose::from(Robot::mount()),
    ));
    let mut next = Instant::from_secs(1);
    for i in 0..3 * 360 {
        let beam = Robot::beam(i);
        if beam.at >= next {
            poses.send(&Sample::new(next, Pose::from(Robot::pose(next))));
            next += Duration::from_millis(ms);
        }
        if let Some(scan) = scanner.ride(beam) {
            scans.send(&scan);
        }
    }
    // The last points need a pose after them.
    poses.send(&Sample::new(next, Pose::from(Robot::pose(next))));
    assert_eq!(link.lost(), 0);
    let mut wire = Vec::new();
    let _ = run_until_stalled(std::pin::pin!(link.run(Wire(&mut wire))));
    let mut painter = Painter::new(Paper::default());
    Receiver::new().feed(&wire, |event| painter.event(&event));
    painter.finish().0
}

struct Wire<'a>(&'a mut Vec<u8>);

impl embedded_io_async::ErrorType for Wire<'_> {
    type Error = std::convert::Infallible;
}

impl embedded_io_async::Write for Wire<'_> {
    async fn write(&mut self, bytes: &[u8]) -> Result<usize, Self::Error> {
        self.0.extend(bytes);
        Ok(bytes.len())
    }

    async fn flush(&mut self) -> Result<(), Self::Error> {
        Ok(())
    }
}

#[test]
fn scans_of_a_moving_robot_line_up_with_the_room() {
    let drawn = drive(20);
    let mut names = Vec::new();
    for (i, thing) in drawn.iter().enumerate() {
        if let Drawn::Points(path, points, None) = thing {
            assert!(worst(points) < 0.005, "{path} {}", worst(points));
            names.push(path.rsplit_once('/').unwrap().1);
            // Shown at the time when the last point was measured.
            assert!(matches!(drawn[i - 1], Drawn::Time(t) if t > 1.0));
        }
    }
    // The last sector of the last turn waits for more beams.
    assert_eq!(names.concat(), "01230123012");

    // The mount never moves, and is where the robot has it.
    let mounts = drawn.iter().filter_map(|d| match d {
        Drawn::Pose(path, position, _) if path == "robot/mount" => Some(position),
        _ => None,
    });
    assert_eq!(mounts.count(), 1);

    // With only a few poses it drives in straight lines between them, which is less exact.
    let rough = drive(200);
    let rough = rough.iter().filter_map(|d| match d {
        Drawn::Points(_, points, _) => Some(worst(points)),
        _ => None,
    });
    let rough = rough.fold(0.0, f32::max);
    assert!(rough > 0.01 && rough < 0.3, "{rough}");
}

#[test]
fn points_do_not_wait_forever_for_a_pose() {
    let mut painter = Painter::new(Paper::default());
    let pose = |ms, x| {
        let pose = Isometry3::translation(x, 0.0, 0.0);
        Sample::new(Instant::from_millis(ms), Pose::from(pose))
    };
    painter
        .samples("robot", [pose(1_000, 1.0), pose(1_100, 2.0)])
        .unwrap();
    let cloud = |ms, z| {
        let mut cloud = Cloud::<_, 2>::new(1.0, 0);
        assert!(cloud.push([0, 0, z, 255]));
        Sample::new(Instant::from_millis(ms), cloud)
    };
    // The first one is between the poses. The second one is after the last pose, and so late
    // that the third one shows it.
    let clouds = [cloud(1_050, 1), cloud(1_200, 2), cloud(1_500, 3)];
    painter.samples("robot/lidar", clouds).unwrap();
    let seen = |drawn: Vec<Drawn>| {
        let points = drawn.into_iter().filter_map(|d| match d {
            Drawn::Points(path, points, brightness) => {
                assert_eq!(brightness, Some(vec![1.0]));
                assert_eq!(path, "robot/lidar/0");
                Some(points[0])
            }
            _ => None,
        });
        points.collect::<Vec<_>>()
    };
    let expected = [[1.5, 0.0, 1.0], [2.0, 0.0, 2.0], [2.0, 0.0, 3.0]];
    assert_eq!(seen(painter.finish().0), expected);
}

#[test]
fn sectors_from_an_older_turn_go_away() {
    let mut painter = Painter::new(Paper::default());
    let cloud = |turn, x| {
        let mut cloud = Cloud::<_, 2>::new(1.0, turn);
        assert!(cloud.push([x, 0, 0]));
        Sample::new(Instant::from_secs(1), cloud)
    };
    let turns = [1, 1, 1, 2, 3].map(|turn| cloud(turn, turn as i16));
    painter.samples("lidar", turns).unwrap();
    let points = |i: usize, x: f32| {
        let points = if x > 0.0 { vec![[x, 0.0, 0.0]] } else { vec![] };
        Drawn::Points(format!("lidar/{i}"), points, None)
    };
    let drawn = painter.finish().0;
    let drawn: Vec<_> = drawn
        .into_iter()
        .filter(|d| !matches!(d, Drawn::Time(_)))
        .collect();
    // Turn 2 had one sector, so when it is over, two from turn 1 are left.
    let expected = [
        (0, 1.0),
        (1, 1.0),
        (2, 1.0),
        (0, 2.0),
        (1, 0.0),
        (2, 0.0),
        (0, 3.0),
    ];
    assert_eq!(drawn, expected.map(|(i, x)| points(i, x)));
}

#[test]
fn a_pose_that_makes_no_sense_is_drawn_as_numbers() {
    let pose = |position, rotation| Pose { position, rotation };
    let drawn = draw([
        pose([0.0; 3], [0.0; 4]),
        pose([f32::NAN, 0.0, 0.0], [0.0, 0.0, 0.0, 1.0]),
    ]);
    assert_eq!(drawn.len(), 14);
    assert!(drawn.iter().all(|d| matches!(d, Drawn::Number(..))));
}

#[test]
fn beams_without_an_echo_are_not_drawn() {
    let mut scan = Scan::<3>::new(1.0, 0);
    for (range, angle) in [(2, 0.0), (0, 0.1), (3, 0.0)] {
        assert!(scan.push(Beam { range, angle }));
    }
    let expected = Drawn::Points("x/0".into(), vec![[2.0, 0.0, 0.0], [3.0, 0.0, 0.0]], None);
    let mut painter = Painter::new(Paper::default());
    let sample = Sample::new(Instant::from_secs(1), scan);
    painter.samples("x", [sample]).unwrap();
    assert!(painter.finish().0.contains(&expected));
}

/// Draws those strips of the images for which `keep` says so, given the image and the strip.
/// Images start one second apart, and lines 10 ms.
fn film(
    shot: Shot,
    images: &[&[u8]],
    size: usize,
    keep: impl Fn(u32, usize) -> bool,
) -> Vec<Drawn> {
    let shot = shot.with_line_time(Duration::from_millis(10));
    let mut painter = Painter::new(Paper::default());
    for (n, image) in (1..).zip(images) {
        let image = Sample::new(Instant::from_secs(n.into()), *image);
        let strips = shot.strips(n, &image, size).enumerate();
        let strips: Vec<Sample<Strip>> = strips
            .filter_map(|(i, strip)| keep(n, i).then_some(strip))
            .collect();
        painter.samples("camera", strips).unwrap();
    }
    let drawn = painter.finish().0;
    // Everything that was drawn, with its time in front.
    let mut kept = Vec::new();
    for pair in drawn.windows(2) {
        if !matches!(pair[1], Drawn::Time(_)) {
            kept.extend(pair.iter().cloned());
        }
    }
    kept.dedup();
    kept
}

fn gray(pixels: &[u8]) -> Drawn {
    let size = [4, pixels.len() as u32 / 4];
    let pixels = pixels.to_vec();
    Drawn::Image("camera".into(), Image::Gray { size, pixels })
}

#[test]
fn strips_become_one_image() {
    let (a, b): (Vec<u8>, Vec<u8>) = ((0..12).collect(), (20..32).collect());
    let shot = Shot::new(4, 3, Pixels::Gray);
    for size in [4, 5, 8, 12, 100] {
        // Each one has the time of its first line.
        let expected = [Drawn::Time(1.0), gray(&a), Drawn::Time(2.0), gray(&b)];
        assert_eq!(film(shot, &[&a, &b], size, |_, _| true), expected);
    }
}

#[test]
fn missing_strips_stay_black_and_are_mentioned_once() {
    let images: Vec<Vec<u8>> = (1..=6).map(|n| vec![n; 12]).collect();
    let images: Vec<&[u8]> = images.iter().map(Vec::as_slice).collect();
    let shot = Shot::new(4, 3, Pixels::Gray);
    // The stream begins in the middle of image 1. Later, some strips get lost, including the
    // whole image 4.
    let keep = |image, strip| match image {
        1 => strip > 0,
        2 => strip != 1,
        3 => strip != 2,
        4 => false,
        _ => true,
    };
    let drawn = film(shot, &images, 4, keep);
    let part = |n: u8, lost: usize| {
        let mut pixels = [n; 12];
        pixels[lost * 4..][..4].fill(0);
        gray(&pixels)
    };
    let expected = [
        Drawn::Time(2.0),
        text("camera", "parts of the images are missing", true),
        part(2, 1),
        Drawn::Time(3.0),
        part(3, 2),
        Drawn::Time(5.0),
        text("camera", "the images are complete again", false),
        gray(&[5; 12]),
        Drawn::Time(6.0),
        gray(&[6; 12]),
    ];
    let drawn: Vec<_> = drawn.into_iter().collect();
    assert_eq!(drawn, expected);
}

#[test]
fn colors_are_right() {
    // White, red, green, blue.
    let color = |pixels: &[u8]| {
        let image = Image::Color {
            size: [4, 1],
            pixels: pixels.to_vec(),
        };
        vec![Drawn::Time(1.0), Drawn::Image("camera".into(), image)]
    };
    let all = |_, _| true;
    let rgb = [255, 255, 255, 255, 0, 0, 0, 255, 0, 0, 0, 255];
    let shot = |pixels| Shot::new(4, 1, pixels);
    assert_eq!(film(shot(Pixels::Rgb), &[&rgb], 7, all), color(&rgb));
    let packed = [0xFF, 0xFF, 0xF8, 0x00, 0x07, 0xE0, 0x00, 0x1F];
    assert_eq!(film(shot(Pixels::Rgb565), &[&packed], 7, all), color(&rgb));
    // Two gray pixels, and two red ones.
    let yuyv = [255, 128, 10, 128, 76, 85, 76, 255];
    let expected = [255, 255, 255, 10, 10, 10, 254, 0, 0, 254, 0, 0];
    assert_eq!(film(shot(Pixels::Yuyv), &[&yuyv], 7, all), color(&expected));

    // What is missing is black in all of them.
    let black = |pixels, data: &[u8]| {
        let drawn = film(shot(pixels), &[data], data.len() / 2, |_, strip| strip == 0);
        match drawn.last() {
            Some(Drawn::Image(_, Image::Color { pixels, .. })) => pixels[6..] == [0; 6],
            other => panic!("{other:?}"),
        }
    };
    assert!(black(Pixels::Rgb, &rgb));
    assert!(black(Pixels::Rgb565, &packed));
    assert!(black(Pixels::Yuyv, &yuyv));
}

#[test]
fn a_jpeg_is_shown_only_if_it_is_complete() {
    let files: Vec<Vec<u8>> = (1..=4).map(|n| vec![n; 100 + usize::from(n)]).collect();
    let files: Vec<&[u8]> = files.iter().map(Vec::as_slice).collect();
    let shot = Shot::new(640, 480, Pixels::Jpeg);
    // Without the end of image 2 and the middle of image 3.
    let keep = |image, strip| !matches!((image, strip), (2, 3) | (3, 1));
    let drawn = film(shot, &files, 30, keep);
    let images: Vec<_> = drawn
        .iter()
        .filter_map(|d| match d {
            Drawn::Image(_, Image::Jpeg(file)) => Some(file.as_slice()),
            _ => None,
        })
        .collect();
    assert_eq!(images, [files[0], files[3]]);
}

#[test]
fn nonsense_does_not_break_the_film() {
    let strip = |image, width, offset, last| Strip {
        image,
        width,
        height: 2,
        pixels: Pixels::Gray,
        offset,
        last,
        data: &[1, 2],
    };
    let strips = [
        strip(1, 2, 3, false),
        strip(1, 2, u32::MAX, true),
        strip(3, 0, 0, true),
        strip(1, u16::MAX, 0, true),
        // The same image number again, after a restart nobody noticed.
        strip(2, 2, 0, false),
        strip(2, 2, 0, false),
        strip(2, 2, 2, true),
    ];
    let mut painter = Painter::new(Paper::default());
    let samples = strips.map(|strip| Sample::new(Instant::from_secs(1), strip));
    painter.samples("x", samples).unwrap();
    let drawn = painter.finish().0;
    let mut images = drawn.iter().filter(|d| matches!(d, Drawn::Image(..)));
    // Images 1 and 2, and image 2 again.
    assert_eq!(images.clone().count(), 3);
    let last = images.next_back();
    let image = Image::Gray {
        size: [2, 2],
        pixels: vec![1, 2, 1, 2],
    };
    assert_eq!(last, Some(&Drawn::Image("x".into(), image)));
}

#[test]
fn warnings_read_like_those_of_the_library() {
    use surf::watch::{Checks, Monitor};

    let checks = Checks::new().range(0.0, 5.0).calm(1);
    let mut monitor = Monitor::<[f32; 2]>::new("pump", checks);
    let mut warnings = vec![];
    for reading in [[1.0, 1.0], [9.0, 1.0], [1.0, -2.5]] {
        let sample = Sample::new(Instant::from_secs(1), reading);
        monitor.check(&sample, |warning| warnings.push(warning.value));
    }
    let texts: Vec<_> = warnings.iter().map(ToString::to_string).collect();
    let expected = [
        text("x", "pump: Range is 9.000, limit 5.000", true),
        text("x", "pump: Range is fine again", false),
        text("x", "pump[1]: Range is -2.500, limit 0.000", true),
    ];
    assert_eq!(draw(warnings), expected);
    // The same words as in the library.
    for (drawn, text) in expected.iter().zip(texts) {
        assert!(matches!(drawn, Drawn::Text(_, shown, _) if *shown == text));
    }
}
