//! Batches, blocks and the codec for sensors: exact, and as small as promised.
#![cfg(all(feature = "std", feature = "stream"))]
#![expect(
    clippy::cast_possible_truncation,
    clippy::cast_sign_loss,
    clippy::float_cmp,
    reason = "test data is made to fit, and these numbers have to be exact"
)]

use std::f64::consts::TAU;

use embassy_time::{Duration, Instant};
use surf::{
    Ride, Sample,
    codec::{Codec, Rice},
    link::Value,
    pack::{Batch, Batcher, Block, Quantize, Reading},
    postcard,
    postcard_schema::Schema,
    serde::{Serialize, de::DeserializeOwned},
    stress::Rng,
};

const fn ms(n: u64) -> Duration {
    Duration::from_millis(n)
}

/// Compresses, restores and compares. Returns the size in percent.
fn percent(codec: Rice, data: &[u8]) -> f64 {
    let mut to = vec![0; data.len() * 5 + 64];
    let size = codec.encode(data, &mut to).unwrap();
    let mut restored = vec![0; data.len()];
    // The decoder must not depend on its own settings.
    assert_eq!(Rice::new(4, 9).decode(&to[..size], &mut restored), Some(()));
    assert_eq!(restored, data);
    // Every part that is cut off is missed.
    for cut in [1, 2, size / 2] {
        let mut restored = vec![0; data.len()];
        let ended = codec.decode(&to[..size - cut], &mut restored);
        assert!(ended.is_none() || cut == 1 || restored == data);
    }
    100.0 * size as f64 / data.len() as f64
}

fn bytes(value: &impl Serialize) -> Vec<u8> {
    postcard::to_allocvec(value).unwrap()
}

/// A room of 6 by 4 meters with some pillars, seen by a laser scanner with 10 mm of noise.
fn scan(rng: &mut Rng, x: f64) -> Vec<u16> {
    let y = 1.5;
    let distance = |i: u32| {
        let (dy, dx) = ((f64::from(i) + 0.5) / 1_080.0 * TAU).sin_cos();
        let wall = |d: f64, near: f64, far: f64| if d > 0.0 { far / d } else { -near / d };
        let mut nearest = wall(dx, x, 6.0 - x).min(wall(dy, y, 4.0 - y));
        for (px, py, radius) in [(4.0, 2.5, 0.3), (1.0, 3.0, 0.2), (3.0, 0.6, 0.15_f64)] {
            let (px, py) = (px - x, py - y);
            let along = px * dx + py * dy;
            let aside = px * px + py * py - along * along;
            if along > 0.0 && aside < radius * radius {
                nearest = nearest.min(along - (radius * radius - aside).sqrt());
            }
        }
        (nearest * 1_000.0 + 10.0 * rng.normal()).round() as u16
    };
    (0..1_080).map(distance).collect()
}

/// A motion sensor with 12 steps of noise, read every millisecond, give or take a few µs.
fn motion(rng: &mut Rng, n: u32) -> Vec<Sample<[i16; 3]>> {
    let reading = |i: u32| {
        let t = f64::from(i) / 1_000.0;
        let axis = |a: u32| {
            let a = f64::from(a);
            let turning = 4_000.0 * (t * (1.0 + a * 0.7)).sin();
            (turning + 800.0 * (t * 20.0 + a).sin() + 12.0 * rng.normal()).round() as i16
        };
        let numbers = [0, 1, 2].map(axis);
        let at = 3_600_000_000 + u64::from(i) * 1_000 + rng.bits() % 8;
        Sample::new(Instant::from_micros(at), numbers)
    };
    (0..n).map(reading).collect()
}

/// A gray image with shading, edges, texture and 2 steps of noise.
fn image(rng: &mut Rng, width: u32, height: u32) -> Vec<u8> {
    let pixel = |i: u32| {
        let (x, y) = (i % width, i / width);
        let (fx, fy) = (f64::from(x), f64::from(y));
        let mut light = 90.0 + 40.0 * (fx / 90.0).sin() + 30.0 * (fy / 70.0).cos();
        if (x / 64 + y / 48) % 3 == 0 {
            light += 45.0;
        }
        if x > 200 && y > 150 {
            light += 12.0 * (fx * 0.9).sin() * (fy * 0.7).sin();
        }
        (light + 2.0 * rng.normal()).round().clamp(0.0, 255.0) as u8
    };
    (0..width * height).map(pixel).collect()
}

#[test]
fn it_reaches_the_documented_sizes() {
    let rng = &mut Rng::new(1);
    let scans: Vec<f64> = (0..20)
        .map(|i| {
            let block = Block::<u16, 1_080>::new(0.001, &scan(rng, 2.0 + f64::from(i) / 100.0));
            percent(Block::<u16, 1_080>::CODEC, &bytes(&block.unwrap()))
        })
        .collect();
    let lidar = scans.iter().sum::<f64>() / 20.0;
    assert!((38.0..46.0).contains(&lidar), "lidar {lidar}");

    let gray = image(rng, 320, 240);
    // In strips of 16 lines, as a chip would send it.
    let strips: Vec<f64> = gray
        .chunks(320 * 16)
        .map(|strip| {
            let block = Block::<u8, 5_120>::new(1.0, strip).unwrap();
            percent(Block::<u8, 5_120>::CODEC.with_line(320), &bytes(&block))
        })
        .collect();
    let camera = strips.iter().sum::<f64>() / strips.len() as f64;
    assert!((44.0..52.0).contains(&camera), "camera {camera}");
    // Looking at the line above pays off.
    let flat = percent(Rice::new(1, 1), &gray);
    assert!(camera < flat - 3.0, "{camera} {flat}");

    // Compared with sending every reading by itself, which takes 4 more bytes in a frame.
    let samples = motion(rng, 3_200);
    let single: usize = samples.iter().map(|s| bytes(s).len() + 4).sum();
    let mut batcher = Batcher::<_, 32>::new(ms(1_000));
    let batches: Vec<_> = samples.iter().filter_map(|s| batcher.ride(*s)).collect();
    let mut size = 0;
    for batch in &batches {
        let data = bytes(batch);
        percent(Batch::<[i16; 3], 32>::CODEC, &data);
        let mut to = vec![0; 1_000];
        size += Batch::<[i16; 3], 32>::CODEC.encode(&data, &mut to).unwrap() + 4 + 2;
    }
    assert_eq!(batches.len(), 100);
    let (single, packed) = (single as f64 / 3_200.0, size as f64 / 3_200.0);
    println!("lidar {lidar:.1}%, camera {camera:.1}%, motion {single:.1} -> {packed:.1} bytes");
    assert!((15.0..18.0).contains(&single), "{single}");
    assert!((4.0..5.5).contains(&packed), "{packed}");
}

#[test]
fn bad_luck_costs_little() {
    // Random bytes cannot shrink. They must not explode either.
    let rng = &mut Rng::new(2);
    let noise: Vec<u8> = (0..4_000).map(|_| rng.bits() as u8).collect();
    for (width, most) in [(1, 125.0), (2, 115.0), (4, 110.0)] {
        let size = percent(Rice::new(width, 1), &noise);
        assert!(size < most, "{width} bytes: {size}");
    }
    // The worst case: calm for long, then extreme jumps in every number.
    let mut jumpy = vec![0_u8; 2_000];
    for (i, byte) in jumpy.iter_mut().enumerate().skip(1_000) {
        *byte = if i % 2 == 0 { 0 } else { 0x80 };
    }
    assert!(percent(Rice::new(1, 1), &jumpy) < 100.0);
    // Extreme values of every width, where differences overflow.
    let extremes = [0_u32, u32::MAX, 1 << 31, (1 << 31) - 1, 0, 1, u32::MAX - 1];
    let extremes: Vec<u8> = extremes.iter().flat_map(|n| n.to_le_bytes()).collect();
    for width in [1, 2, 4] {
        percent(Rice::new(width, 1), &extremes);
        percent(Rice::new(width, 1).with_line(2), &extremes);
    }
}

fn unpacked<T: Serialize + Schema>(value: &T) -> Value {
    Value::read(&T::SCHEMA.into(), &bytes(value)).expect("matches its description")
}

fn list(numbers: &[f64]) -> Value {
    Value::List(numbers.iter().map(|n| Value::Number(*n)).collect())
}

/// Through a batch and back, as bytes and as seen by a viewer.
fn check_batch<T, const C: usize>(readings: [T; 3], numbers: [[f64; C]; 3])
where
    T: Reading + PartialEq + std::fmt::Debug,
    Batch<T, 4>: Serialize + DeserializeOwned + Schema,
{
    let mut batch = Batch::<T, 4>::new(0.5);
    // Too long for two bytes, then too long for one.
    for (after, reading) in [0, 70_000, 300].into_iter().zip(readings) {
        assert!(batch.push(Duration::from_ticks(after), reading));
    }
    let data = bytes(&batch);
    assert_eq!(postcard::from_bytes::<Batch<T, 4>>(&data).unwrap(), batch);
    percent(Batch::<T, 4>::CODEC, &data);
    let samples: Vec<_> = batch.samples(Instant::from_ticks(1_000)).collect();
    assert_eq!(
        samples.iter().map(|s| s.value).collect::<Vec<_>>(),
        readings
    );
    let times: Vec<_> = samples.iter().map(|s| s.at.as_ticks()).collect();
    assert_eq!(times, [1_000, 71_000, 71_300]);

    let rows = numbers.map(|row| list(&row.map(|n| n * 0.5)));
    let expected = Value::Struct {
        name: "Batch".into(),
        fields: vec![
            ("after".into(), list(&[70_000.0, 70_000.0, 300.0])),
            ("rows".into(), Value::List(rows.to_vec())),
        ],
    };
    assert_eq!(unpacked(&batch), expected);
    // Cut off anywhere, it is noticed.
    for size in 0..data.len() {
        assert!(postcard::from_bytes::<Batch<T, 4>>(&data[..size]).is_err());
    }
}

#[test]
fn batches_of_every_type_survive() {
    check_batch([1_u8, 255, 7], [[1.0], [255.0], [7.0]]);
    check_batch([[-128_i8, 127]; 3], [[-128.0, 127.0]; 3]);
    check_batch(
        [[i16::MIN, 0, i16::MAX]; 3],
        [[-32_768.0, 0.0, 32_767.0]; 3],
    );
    check_batch([u16::MAX, 0, 1], [[65_535.0], [0.0], [1.0]]);
    check_batch([[i32::MIN], [-1], [5]], [[-2_147_483_648.0], [-1.0], [5.0]]);
    check_batch([[u32::MAX, 3]; 3], [[4_294_967_295.0, 3.0]; 3]);

    let block = Block::<i16, 5>::new(0.1, &[-3, 0, 32_767]).unwrap();
    assert_eq!(
        postcard::from_bytes::<Block<i16, 5>>(&bytes(&block)).unwrap(),
        block
    );
    let tenth = f64::from(0.1_f32);
    let numbers = list(&[-3.0 * tenth, 0.0, 32_767.0 * tenth]);
    let fields = vec![("numbers".into(), numbers)];
    assert_eq!(
        unpacked(&block),
        Value::Struct {
            name: "Block".into(),
            fields
        }
    );
    assert!(Block::<u8, 2>::new(1.0, &[1, 2, 3]).is_none());

    // The wrong type or too many numbers are refused.
    let two = bytes(&Batch::<[i16; 2], 4>::new(1.0));
    assert!(postcard::from_bytes::<Batch<[i16; 3], 4>>(&two).is_err());
    let large = bytes(&Block::<u8, 9>::new(1.0, &[1; 9]).unwrap());
    assert!(postcard::from_bytes::<Block<u8, 8>>(&large).is_err());
}

#[test]
fn batchers_keep_every_sample_and_its_exact_time() {
    let mut rng = Rng::new(3);
    for wait in [0, 50, 100_000] {
        let mut at = 5_000;
        let samples: Vec<_> = (0..1_000)
            .map(|i| {
                // Mostly regular, sometimes a pause, once a week without data, once back in time.
                at += match i {
                    300 => 604_800_000_000,
                    _ if rng.bits().is_multiple_of(50) => 200_000,
                    _ => rng.bits() % 20_000,
                };
                if i == 600 {
                    at -= 1_000_000;
                }
                let sample = Sample::new(Instant::from_micros(at), [i as i16, -(i as i16)]);
                sample.give_or_take(Duration::from_micros(i % 7))
            })
            .collect();
        let mut batcher = Batcher::<_, 16>::new(ms(wait)).with_scale(2.0);
        let batches: Vec<_> = samples.iter().filter_map(|s| batcher.ride(*s)).collect();
        let mut back = vec![];
        for batch in &batches {
            assert!((1..=16).contains(&batch.value.len()) && batch.value.scale() == 2.0);
            let part: Vec<_> = batch.value.samples(batch.at).collect();
            assert!(part.last().unwrap().at - part[0].at <= ms(wait));
            let original = &samples[back.len()..back.len() + part.len()];
            assert_eq!(
                batch.timing,
                original.iter().map(|s| s.timing).max().unwrap()
            );
            back.extend(part);
        }
        assert!(back.len() > 1_000 - 17);
        let same = |(a, b): (&Sample<_>, &Sample<_>)| (a.at, a.value) == (b.at, b.value);
        assert!(back.iter().zip(&samples).all(same), "wait {wait}");
    }
}

#[test]
fn quantizing_errs_by_half_a_step_at_most() {
    fn at<T>(value: T) -> Sample<T> {
        Sample::new(Instant::from_ticks(1), value)
    }

    let mut rng = Rng::new(4);
    let mut quantize = Quantize::<i16>::new(0.25);
    for _ in 0..10_000 {
        let value = (1_000.0 * rng.normal()) as f32;
        let number = quantize.ride(at(value)).unwrap().value;
        assert!((f32::from(number) * 0.25 - value).abs() <= 0.125);
    }
    for wrong in [f32::NAN, f32::INFINITY, 1e9, -1e9, 8_192.0] {
        assert_eq!(quantize.ride(at(wrong)), None, "{wrong}");
    }
    assert_eq!(quantize.ride(at([1.0, -2.0])).unwrap().value, [4, -8]);
    assert_eq!(quantize.ride(at([1.0, f32::NAN])), None);
}

#[test]
fn half_filled_batches_survive_in_a_recording() {
    use embassy_sync::blocking_mutex::raw::NoopRawMutex;
    use surf::black_box::{BlackBox, Recording};

    let samples = motion(&mut Rng::new(5), 1_000);
    let make = || Batcher::<[i16; 3], 16>::new(ms(1_000));
    let black_box = BlackBox::<NoopRawMutex, 4_096>::new(0);
    // Checkpoints fall into the middle of batches.
    let mut device = black_box.record(0, 21, make());
    let batches: Vec<_> = samples.iter().filter_map(|s| device.ride(*s)).collect();
    black_box.freeze();
    let mut image = black_box.image().unwrap();
    let mut data = vec![0; image.size()];
    image.read(&mut data);
    let recording = Recording::parse(&data).unwrap();
    let replayed = recording.replay::<Sample<[i16; 3]>, _>(0, make()).unwrap();
    assert_eq!(replayed.mismatches, 0);
    assert!(replayed.outputs.len() > 5);
    assert!(batches.ends_with(&replayed.outputs));
}

#[test]
fn a_fast_sensor_fits_through_a_small_link() {
    use embassy_sync::blocking_mutex::raw::NoopRawMutex;
    use std::pin::pin;
    use surf::{
        link::{Event, Link, Receiver},
        replay::run_until_stalled,
    };

    /// Keeps everything.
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

    let samples = motion(&mut Rng::new(6), 1_024);
    let link = Link::<NoopRawMutex, 16_384>::new(0);
    let tx = link
        .tx::<Batch<[i16; 3], 32>>("motion")
        .with(Batch::<[i16; 3], 32>::CODEC);
    let mut batcher = Batcher::new(ms(1_000)).with_scale(0.5);
    for sample in &samples {
        if let Some(batch) = batcher.ride(*sample) {
            tx.send(&batch);
        }
    }
    assert_eq!(link.lost(), 0);
    let mut wire = vec![];
    assert!(run_until_stalled(pin!(link.run(Wire(&mut wire)))).is_pending());
    assert!(wire.len() < 1_024 * 6, "{}", wire.len());

    let mut back = vec![];
    Receiver::new().feed(&wire, |event| {
        if let Event::Sample { value, at, .. } = event {
            let batch: Batch<[i16; 3], 32> = postcard::from_bytes(value).unwrap();
            let start = Instant::from_micros((at * 1e6).round() as u64);
            back.extend(batch.samples(start));
        }
    });
    assert_eq!(back, samples);
}

#[test]
fn the_format_stays_the_same() {
    // Devices and computers may run different versions. If this fails, give the codec a new id.
    let numbers: Vec<u8> = (0..23)
        .chain(
            [100_i16, 101, 99, 103, 103, 90, 5_000, 5_001]
                .iter()
                .flat_map(|n| n.to_le_bytes()),
        )
        .collect();
    let mut to = [0; 100];
    let size = Rice::new(2, 1).encode(&numbers, &mut to).unwrap();
    let hex: Vec<_> = to[..size].iter().map(|b| format!("{b:02x}")).collect();
    assert_eq!(
        hex.concat(),
        "020100001700000102030405060708090a0b0c0d0e0f1011121314151600640af83f3fffffe4cb8004"
    );
    let mut restored = [0; 39];
    assert_eq!(Rice::new(2, 1).decode(&to[..size], &mut restored), Some(()));
    assert_eq!(restored[..], numbers);
}
