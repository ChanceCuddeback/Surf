//! Scans and clouds as messages: what they look like on the wire, and how small they get.
#![cfg(all(feature = "std", feature = "stream", feature = "nalgebra"))]

use std::f64::consts::{PI, TAU};

use embassy_time::Duration;
use surf::{
    codec::{Codec, Rice},
    lidar::{Beam, Cloud, Pose, Scan},
    link::Value,
    nalgebra::{Isometry2, Isometry3, Point3, Translation3, UnitQuaternion, Vector2, Vector3},
    postcard,
    postcard_schema::Schema,
    serde::Serialize,
    stress::Rng,
};

/// Half the size of the room, whose middle is at zero.
const ROOM: [f64; 2] = [4.0, 3.0];
/// How many beams a turn has.
const BEAMS: u32 = 720;

/// How far a scanner in the middle sees in the direction `angle`.
fn distance(angle: f64) -> f64 {
    let (dy, dx) = angle.sin_cos();
    (ROOM[0] / dx.abs()).min(ROOM[1] / dy.abs())
}

/// So many sectors in a row, with noise in mm.
fn sectors<const N: usize>(count: u32, noise: &mut impl FnMut() -> f64) -> Vec<Scan<N>> {
    let mut beams = (0..).map(|i| {
        let angle = f64::from(i) / f64::from(BEAMS) * TAU;
        Beam {
            range: (distance(angle) * 1_000.0 + noise()).round() as u16,
            angle: angle as f32,
        }
    });
    let sector = |_| {
        let mut scan = Scan::new(0.001, 1);
        assert!(beams.by_ref().take(N).all(|beam| scan.push(beam)));
        scan.with_duration(Duration::from_micros(139 * (N as u64 - 1)))
    };
    (0..count).map(sector).collect()
}

#[test]
fn an_angle_that_is_not_a_number_has_no_echo() {
    let mut scan = Scan::<3>::new(1.0, 0);
    for angle in [0.5, f32::NAN, 1.0] {
        assert!(scan.push(Beam { range: 7, angle }));
    }
    let echoes: Vec<_> = scan
        .echoes()
        .map(|(_, angle, range)| (angle, range))
        .collect();
    assert_eq!((scan.len(), echoes.len()), (3, 2));
    assert!((echoes[0].0 - 0.5).abs() < 1e-4 && (echoes[1].0 - 1.0).abs() < 1e-4);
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
    let scans = sectors::<100>(2, &mut || 0.0);
    let bytes = round_trip(&scans[1]);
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
    for (point, (_, angle, range)) in points.iter().zip(scans[1].echoes()) {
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
    let (mut plain, mut packed) = (0, 0);
    for scan in sectors::<120>(60, &mut || 10.0 * rng.normal()) {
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
        let wall = distance(angle);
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
