//! Scans of a known room by a scanner that moves: every point has to be on a wall.
#![cfg(all(feature = "std", feature = "stream", feature = "nalgebra"))]
#![expect(
    clippy::cast_possible_truncation,
    clippy::cast_sign_loss,
    clippy::float_cmp,
    reason = "test data is made to fit, and these numbers have to be exact"
)]

use std::f64::consts::{PI, TAU};

use embassy_time::{Duration, Instant};
use surf::{
    Ride, Sample,
    black_box::Memory,
    codec::{Codec, Rice},
    lidar::{Beam, Cloud, Pose, Scan, Scanner, Twist},
    link::Value,
    nalgebra::{
        Isometry2, Isometry3, Point2, Point3, Translation3, UnitQuaternion, Vector2, Vector3,
    },
    postcard,
    postcard_schema::Schema,
    serde::Serialize,
    stress::Rng,
};

/// Half the size of the room, whose middle is at zero.
const ROOM: [f64; 2] = [4.0, 3.0];
const BEAMS: u64 = 720;
/// Microseconds between two beams, for about 10 turns per second.
const STEP: u64 = 139;

/// The position after `t` seconds, by driving in tiny steps instead of with a formula.
fn drive(motion: Twist, t: f64) -> Isometry2<f64> {
    let steps = 2_000;
    let dt = t / f64::from(steps);
    let speed = Vector2::new(f64::from(motion.forward), f64::from(motion.left));
    let turning = f64::from(motion.turning);
    let mut at = Vector2::zeros();
    for i in 0..steps {
        let angle = turning * dt * (f64::from(i) + 0.5);
        at += nalgebra::Rotation2::new(angle) * speed * dt;
    }
    Isometry2::new(at, turning * t)
}

/// How far a scanner at `pose` sees in the direction `angle`.
fn distance(pose: &Isometry2<f64>, angle: f64) -> f64 {
    let (dy, dx) = (pose.rotation.angle() + angle).sin_cos();
    let wall = |at: f64, d: f64, size: f64| (size * d.signum() - at) / d;
    let at = pose.translation.vector;
    wall(at.x, dx, ROOM[0]).min(wall(at.y, dy, ROOM[1]))
}

/// How far a point is from the nearest wall.
fn off(point: Point2<f64>) -> f64 {
    let [x, y] = [point.x.abs() - ROOM[0], point.y.abs() - ROOM[1]];
    // Outside or inside of a rectangle.
    let outside = x.max(0.0).hypot(y.max(0.0));
    (outside + x.max(y).min(0.0)).abs()
}

const fn beam_time(i: u64) -> Instant {
    Instant::from_micros(5_000_000 + i * STEP)
}

/// Beams of a scanner that starts in the middle and looks at `direction * i` steps.
fn beams(motion: Twist, direction: f64, n: u64) -> Vec<Sample<Beam>> {
    let beam = |i: u64| {
        let t = (i * STEP) as f64 / 1e6;
        let angle = direction * i as f64 / BEAMS as f64 * TAU;
        let range = distance(&drive(motion, t), angle) * 1_000.0;
        let beam = Beam {
            range: range.round() as u16,
            angle: angle as f32,
        };
        Sample::new(beam_time(i), beam)
    };
    (0..n).map(beam).collect()
}

fn collect<const N: usize>(beams: Vec<Sample<Beam>>) -> Vec<Sample<Scan<N>>> {
    let mut scanner = Scanner::<N>::new(0.001);
    beams.into_iter().filter_map(|b| scanner.ride(b)).collect()
}

const FAST: Twist = Twist {
    forward: 1.5,
    left: -0.4,
    turning: 2.0,
};

/// The largest and average distance from the walls.
fn errors(scans: &[Sample<Scan<100>>], reference: Instant, motion: Twist) -> (f64, f64) {
    // The room is known from the start of the drive.
    let there = drive(FAST, (reference - beam_time(0)).as_micros() as f64 / 1e6);
    let points = scans
        .iter()
        .flat_map(|s| s.value.positions(s.at, reference, motion));
    let off: Vec<f64> = points.map(|p| off(there * p.cast::<f64>())).collect();
    assert!(off.len() >= 700, "{}", off.len());
    let max = off.iter().copied().fold(0.0, f64::max);
    (max, off.iter().sum::<f64>() / off.len() as f64)
}

#[test]
fn a_moving_scanner_sees_straight_walls() {
    for direction in [1.0, -1.0] {
        let scans = collect::<100>(beams(FAST, direction, BEAMS + 1));
        // Seen from the start, from the middle and from the end of the turn.
        for i in [0, BEAMS / 2, BEAMS - 1] {
            let (max, _) = errors(&scans, beam_time(i), FAST);
            assert!(max < 0.003, "{max}");
        }
        // Without the correction it would be a lot worse.
        let (max, average) = errors(&scans, beam_time(0), Twist::default());
        assert!(max > 0.2 && average > 0.05, "{max} {average}");
    }
}

#[test]
fn movement_matches_driving_in_small_steps() {
    let motions = [
        (1.0, 0.0, 0.0),
        (0.0, 1.0, 1e-3),
        (2.0, -1.0, 0.0999),
        (2.0, -1.0, 0.1001),
        (1.0, 0.5, -3.0),
        (-1.0, 0.0, 30.0),
        (0.0, 0.0, 5.0),
    ];
    for (forward, left, turning) in motions {
        let motion = Twist {
            forward,
            left,
            turning,
        };
        let expected = drive(motion, 0.1);
        let actual = motion.after(Duration::from_millis(100)).cast::<f64>();
        let moved = (expected.translation.vector - actual.translation.vector).norm();
        let turned = expected.rotation.angle_to(&actual.rotation).abs();
        assert!(moved < 1e-6 && turned < 1e-6, "{motion:?} {moved} {turned}");
    }
}

#[test]
fn turns_are_split_into_sectors() {
    for direction in [1.0, -1.0] {
        let scans = collect::<100>(beams(FAST, direction, 3 * BEAMS));
        let sizes: Vec<_> = scans
            .iter()
            .map(|s| (s.value.turn(), s.value.len()))
            .collect();
        let turn = |n| [100, 100, 100, 100, 100, 100, 100, 20].map(|size| (n, size));
        let mut expected = [turn(1), turn(2), turn(3)].concat();
        // The last sector waits for more.
        expected.pop();
        assert_eq!(sizes, expected);
        let mut first = 0;
        for scan in &scans {
            assert_eq!(scan.at, beam_time(first));
            let steps = scan.value.len() as u64 - 1;
            assert_eq!(scan.value.duration(), Duration::from_micros(steps * STEP));
            first += steps + 1;
        }
    }
}

#[test]
fn angles_do_not_drift() {
    let scans = collect::<100>(beams(FAST, 1.0, 200 * BEAMS));
    let last = &scans.last().unwrap().value;
    let (_, first, _) = last.echoes().next().unwrap();
    // Sector 7 of its turn starts at 600 beams.
    let expected = 600.0 / 720.0 * TAU - TAU;
    assert!((f64::from(first) - expected).abs() < TAU / 65_536.0);
}

#[test]
fn missing_beams_end_a_sector() {
    let mut all = beams(FAST, 1.0, 101);
    all.drain(40..60);
    let scans = collect::<81>(all.clone());
    // 40, and the other 41 are not full yet.
    assert_eq!(scans.len(), 1);
    assert_eq!(scans[0].value.len(), 40);
    let scans = collect::<41>(all);
    assert_eq!((scans[1].at, scans[1].value.len()), (beam_time(60), 41));

    // A clock that is set back does the same, and beams without an echo keep their place.
    let mut all = beams(FAST, 1.0, 20);
    all[3].value.range = 0;
    for beam in &mut all[10..] {
        beam.at -= Duration::from_secs(1);
    }
    let scans = collect::<10>(all);
    assert_eq!([scans[0].value.len(), scans[1].value.len()], [10, 10]);
    let echoes: Vec<_> = scans[0].value.echoes().map(|e| e.0.as_micros()).collect();
    let expected: Vec<_> = (0..10).filter(|i| *i != 3).map(|i| i * STEP).collect();
    assert_eq!(echoes, expected);
}

#[test]
fn a_sector_is_as_uncertain_as_its_worst_beam() {
    let mut all = beams(FAST, 1.0, 20);
    all[4] = all[4].give_or_take(Duration::from_micros(300));
    let scans = collect::<10>(all);
    let errors: Vec<_> = scans.iter().map(|s| s.timing.as_duration()).collect();
    assert!(errors[0] >= Duration::from_micros(300) && errors[1] < Duration::from_micros(10));
}

#[test]
fn an_angle_that_is_not_a_number_has_no_echo() {
    let mut all = beams(FAST, 1.0, 50);
    all[20].value.angle = f32::NAN;
    let scans = collect::<50>(all);
    let angles: Vec<_> = scans[0].value.echoes().map(|e| f64::from(e.1)).collect();
    assert_eq!(angles.len(), 49);
    for (i, angle) in (0..50).filter(|i| *i != 20).zip(angles) {
        assert!((angle - f64::from(i) / 720.0 * TAU).abs() < TAU / 65_536.0);
    }
}

fn round_trip<T>(value: &T) -> Vec<u8>
where
    T: Serialize + serde::de::DeserializeOwned + PartialEq + std::fmt::Debug,
{
    let bytes = postcard::to_allocvec(value).unwrap();
    assert_eq!(&postcard::from_bytes::<T>(&bytes).unwrap(), value);
    for cut in 0..bytes.len() {
        assert!(postcard::from_bytes::<T>(&bytes[..cut]).is_err());
    }
    bytes
}

#[test]
fn everything_survives_the_trip() {
    let scans = collect::<100>(beams(FAST, -1.0, BEAMS));
    let bytes = round_trip(&scans[1].value);
    // Someone without the type sees the same points.
    let value = Value::read(&Scan::<100>::SCHEMA.into(), &bytes).unwrap();
    let Value::Struct { name, fields } = value else {
        panic!("{value:?}")
    };
    assert_eq!(name, "Scan");
    assert_eq!(fields[0], ("turn".into(), Value::Number(1.0)));
    let Value::List(points) = &fields[2].1 else {
        panic!("no points")
    };
    assert_eq!(points.len(), 100);
    for (point, (_, angle, range)) in points.iter().zip(scans[1].value.echoes()) {
        let Value::List(point) = point else { panic!() };
        let [Value::Number(r), Value::Number(a)] = point[..] else {
            panic!("{point:?}")
        };
        assert!((r - f64::from(range)).abs() < 1e-5 && (a - f64::from(angle)).abs() < 1e-6);
    }

    let mut cloud = Cloud::<_, 8>::new(0.002, 7);
    assert!(cloud.push([1, -2, 3, 250]) && cloud.push([i16::MIN, 0, i16::MAX, 0]));
    let bytes = round_trip(&cloud);
    let value = Value::read(&Cloud::<[i16; 4], 8>::SCHEMA.into(), &bytes).unwrap();
    let text = format!("{value:?}");
    assert!(text.contains("250.0") && text.contains("65.53"), "{text}");
    // So is half a point: one byte less, and the size says so.
    let mut half = bytes.clone();
    half.pop();
    half[6] -= 1;
    assert!(postcard::from_bytes::<Cloud<[i16; 4], 8>>(&half).is_err());
    half.pop();
    half[6] -= 1;
    assert!(postcard::from_bytes::<Cloud<[i16; 4], 8>>(&half).is_err());
    // Points with other columns are refused, and so are too many.
    assert!(postcard::from_bytes::<Cloud<[i16; 3], 8>>(&bytes).is_err());
    assert!(postcard::from_bytes::<Cloud<[i16; 4], 1>>(&bytes).is_err());
}

#[test]
fn the_format_stays_the_same() {
    let mut scan = Scan::<4>::new(1.0, 2).with_duration(Duration::from_ticks(3));
    for (range, angle) in [(0x0102, PI / 2.0), (0x0304, PI)] {
        let angle = angle as f32;
        assert!(scan.push(Beam { range, angle }));
    }
    let bytes = postcard::to_allocvec(&scan).unwrap();
    let expected = [0, 0, 0x80, 0x3F, 2, 3, 8, 2, 1, 0, 0x40, 4, 3, 0, 0x40];
    assert_eq!(bytes, expected);

    let mut cloud = Cloud::<_, 4>::new(1.0, 2);
    cloud.push([1, -1, 0x0102]);
    let bytes = postcard::to_allocvec(&cloud).unwrap();
    assert_eq!(bytes, [0, 0, 0x80, 0x3F, 2, 3, 6, 1, 0, 0xFF, 0xFF, 2, 1]);
}

#[test]
fn clouds_can_be_moved() {
    let scans = collect::<100>(beams(FAST, 1.0, 200));
    let scan = &scans[0];
    let flat = scan.value.cloud(scan.at, scan.at, FAST);
    let positions = scan.value.positions(scan.at, scan.at, FAST);
    for (a, b) in flat.positions().zip(positions) {
        assert!((a - Point3::new(b.x, b.y, 0.0)).norm() < 0.001);
    }

    // The scanner is 1 m high and tilted, so that "forward" looks at the ceiling.
    let tilted = UnitQuaternion::from_axis_angle(&-Vector3::y_axis(), (PI / 2.0) as f32);
    let pose = Isometry3::from_parts(Translation3::new(0.0, 0.0, 1.0), tilted);
    let mut cloud = Cloud::<_, 4>::new(0.001, 0);
    cloud.push([2_000, 500, 0, 77]);
    let moved = cloud.moved(&pose).unwrap();
    assert_eq!(moved.points(), [[0, 500, 3_000, 77]]);
    // 32.768 m is the end at this scale.
    let far = Isometry3::translation(31.0, 0.0, 0.0);
    assert!(cloud.moved(&far).is_none());
    let mut cloud = Cloud::<[i16; 3], 4>::new(0.001, 0);
    assert!(!cloud.push_at(Point3::new(0.0, 33.0, 0.0)));
    assert!(!cloud.push_at(Point3::new(0.0, f32::NAN, 0.0)));
}

#[test]
fn poses_keep_their_directions() {
    let flat = Pose::from(Isometry2::new(Vector2::new(1.0, 2.0), 1.0_f32));
    assert_eq!(flat.position, [1.0, 2.0, 0.0]);
    let expected = [0.0, 0.0, 0.5_f32.sin(), 0.5_f32.cos()];
    for (a, b) in flat.rotation.iter().zip(expected) {
        assert!((a - b).abs() < 1e-6);
    }
}

#[test]
fn a_scanner_continues_from_a_recording() {
    let all = beams(FAST, 1.0, 3 * BEAMS);
    let mut one = Scanner::<100>::new(0.001);
    let mut other = Scanner::<100>::new(0.001);
    for (i, beam) in all.into_iter().enumerate() {
        if i == 1_234 {
            let bytes = postcard::to_allocvec(&one.state()).unwrap();
            other.restore(postcard::from_bytes(&bytes).unwrap());
        }
        let expected = one.ride(beam);
        if i >= 1_234 {
            assert_eq!(other.ride(beam), expected);
        }
    }
}

/// Bytes with and without the codec.
fn sizes(codec: Rice, data: &impl Serialize) -> (usize, usize) {
    let data = postcard::to_allocvec(data).unwrap();
    let mut to = vec![0; 2 * data.len() + 64];
    let size = codec.encode(&data, &mut to).unwrap();
    let mut restored = vec![0; data.len()];
    codec.decode(&to[..size], &mut restored).unwrap();
    assert_eq!(restored, data);
    (data.len(), size)
}

#[test]
fn sectors_shrink() {
    let mut rng = Rng::new(3);
    let mut all = beams(FAST, 1.0, 10 * BEAMS);
    for beam in &mut all {
        let noise = 10.0 * rng.normal();
        beam.value.range = (f64::from(beam.value.range) + noise).round() as u16;
    }
    let (mut plain, mut packed) = (0, 0);
    for scan in collect::<120>(all) {
        let (a, b) = sizes(Scan::<120>::CODEC, &scan);
        plain += a;
        packed += b;
    }
    println!("scans: {:.1}%", 100.0 * packed as f64 / plain as f64);
    assert!(packed * 100 < plain * 50);

    // Sixteen lasers that take turns, each on its own cone, 0.5 m above the floor. Those that
    // look down see rings on the floor, and the others see walls.
    let mut cloud = Cloud::<[i16; 3], 384>::new(0.005, 1);
    for i in 0..384_u32 {
        let (step, laser) = (f64::from(i / 16), f64::from(i % 16));
        let tilt = (laser - 7.5) * 2.0_f64.to_radians();
        let angle = step * 0.2_f64.to_radians();
        let wall = distance(&Isometry2::identity(), angle);
        let floor = if tilt < 0.0 { -0.5 / tilt.tan() } else { wall };
        let range = wall.min(floor) + 0.01 * rng.normal();
        let point = [range * angle.cos(), range * angle.sin(), range * tilt.tan()];
        let [x, y, z] = point.map(|v| v as f32);
        assert!(cloud.push_at(Point3::new(x, y, z)));
    }
    let (plain, packed) = sizes(Cloud::<[i16; 3], 384>::codec(16), &cloud);
    let (_, worse) = sizes(Cloud::<[i16; 3], 384>::CODEC, &cloud);
    println!("cloud: {plain} {packed}, neighbors in the list: {worse}");
    assert!(packed * 100 < plain * 45 && worse > packed);
}
