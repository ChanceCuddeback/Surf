//! What gets drawn for each kind of value, without opening a window.

use crabsurf_view::{Canvas, Painter};
use embassy_time::{Duration, Instant};
use surf::{
    Sample, Uncertain,
    health::{Report, Status},
    kalman::{Estimate, Fused, Verdict},
    lidar::{Beam, Cloud, Pose, Scan, Scanner, Twist},
    link::{Event, Receiver},
    nalgebra::{Isometry3, Matrix2, Translation3, UnitQuaternion, Vector2, Vector3},
    ops::Crossing,
    pack::{Batch, Block},
    postcard_schema::Schema,
    serde::Serialize,
};

#[derive(Debug, Clone, PartialEq)]
enum Drawn {
    Time(f64),
    Number(String, f64),
    List(String, usize),
    Points(String, Vec<[f32; 3]>, Option<Vec<f32>>),
    Pose(String, [f64; 3], f64),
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
        draw([report(Status::Healthy), report(Status::High)]),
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

    let link = Link::<embassy_sync::blocking_mutex::raw::NoopRawMutex, 65_536>::new(1);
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
