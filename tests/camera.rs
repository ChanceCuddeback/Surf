//! Images in strips: nothing lost, nothing pushed out, and as small as promised.
#![cfg(all(feature = "std", feature = "stream"))]
#![expect(
    clippy::cast_possible_truncation,
    clippy::cast_sign_loss,
    reason = "test data is made to fit"
)]

use std::{
    convert::Infallible,
    pin::{Pin, pin},
    sync::{
        Arc, Mutex,
        atomic::{AtomicBool, Ordering},
    },
    task::{Context, Poll, Wake, Waker},
};

use embassy_futures::{join::join, select::select};
use embassy_sync::blocking_mutex::raw::NoopRawMutex;
use embassy_time::{Duration, Instant, MockDriver, Timer};
use embedded_io_async::{ErrorType, Write};
use surf::{
    Sample,
    camera::{Pixels, Shot, Strip},
    codec::{Codec, Plain},
    link::{Event, Link, LinkTx, Receiver, Value},
    postcard,
    postcard_schema::Schema,
    replay,
    stress::Rng,
};

const fn ms(n: u64) -> Duration {
    Duration::from_millis(n)
}

/// All tests of this file share one clock.
static CLOCK: Mutex<()> = Mutex::new(());

fn run_for<F: Future>(time: Duration, future: Pin<&mut F>) -> Poll<F::Output> {
    replay::run_for(future, time, ms(1), |step| MockDriver::get().advance(step))
}

/// A colorful scene with shading, edges and texture.
fn scene(width: u32, height: u32) -> Vec<[f64; 3]> {
    let pixel = |i: u32| {
        let (x, y) = (i % width, i / width);
        let (fx, fy) = (f64::from(x), f64::from(y));
        let light = 0.6 + 0.25 * (fx / 90.0).sin() + 0.15 * (fy / 70.0).cos();
        let mut color = [150.0, 120.0, 90.0];
        if (x / 64 + y / 48) % 3 == 0 {
            color = [60.0, 140.0, 220.0];
        }
        if x > 200 && y > 150 {
            color[0] += 30.0 * (fx * 0.9).sin() * (fy * 0.7).sin();
        }
        color.map(|c| c * light)
    };
    (0..width * height).map(pixel).collect()
}

fn brightness([r, g, b]: [f64; 3]) -> f64 {
    0.299 * r + 0.587 * g + 0.114 * b
}

/// The scene as a camera would send it, with 2 steps of noise in every number.
fn picture(pixels: Pixels, width: u32, height: u32) -> Vec<u8> {
    let scene = scene(width, height);
    let mut rng = Rng::new(5);
    let mut noisy = |n: f64| (n + 2.0 * rng.normal()).round().clamp(0.0, 255.0) as u8;
    match pixels {
        Pixels::Gray => scene.iter().map(|p| noisy(brightness(*p))).collect(),
        Pixels::Rgb => scene.iter().flatten().map(|c| noisy(*c)).collect(),
        Pixels::Rgb565 => {
            let pack = |color: [f64; 3]| {
                let [r, g, b] = color.map(|c| u16::from(noisy(c)));
                (r >> 3 << 11 | g >> 2 << 5 | b >> 3).to_be_bytes()
            };
            scene.into_iter().flat_map(pack).collect()
        }
        Pixels::Yuyv => {
            let pack = |p: &[[f64; 3]]| {
                let y = [brightness(p[0]), brightness(p[1])];
                let u = 128.0 + 0.564 * (p[0][2] - y[0]);
                let v = 128.0 + 0.713 * (p[0][0] - y[0]);
                [y[0], u, y[1], v].map(&mut noisy)
            };
            scene.chunks(2).flat_map(pack).collect()
        }
        // Good enough for something that nobody looks into.
        Pixels::Jpeg => {
            let mut rng = Rng::new(6);
            (0..9_001).map(|_| rng.bits() as u8).collect()
        }
    }
}

const ALL: [Pixels; 5] = [
    Pixels::Gray,
    Pixels::Rgb,
    Pixels::Rgb565,
    Pixels::Yuyv,
    Pixels::Jpeg,
];

fn sample(data: &[u8]) -> Sample<&[u8]> {
    Sample::new(Instant::from_millis(5_000), data).give_or_take(ms(1))
}

#[test]
fn strips_are_whole_lines_with_their_own_time() {
    let line_time = Duration::from_micros(60);
    let shot = Shot::new(320, 240, Pixels::Yuyv).with_line_time(line_time);
    let data = picture(Pixels::Yuyv, 320, 240);
    // Four lines and a bit.
    let strips: Vec<_> = shot.strips(9, &sample(&data), 640 * 4 + 600).collect();
    assert_eq!(strips.len(), 60);
    for (i, strip) in (0_u32..).zip(&strips) {
        assert_eq!(strip.at, Instant::from_millis(5_000) + line_time * (i * 4));
        assert_eq!(strip.timing.as_duration(), ms(1));
        let strip = strip.value;
        assert_eq!((strip.image, strip.offset), (9, i * 2_560));
        assert_eq!((strip.width, strip.height), (320, 240));
        assert_eq!(strip.last, i == 59);
    }
    let back: Vec<u8> = strips.iter().flat_map(|s| s.value.data).copied().collect();
    assert_eq!(back, data);
}

#[test]
fn narrow_strips_never_split_a_pixel() {
    for (pixels, bytes) in [(Pixels::Rgb, 99), (Pixels::Yuyv, 100), (Pixels::Jpeg, 101)] {
        let shot = Shot::new(320, 240, pixels).with_line_time(ms(1));
        let data = picture(pixels, 320, 240);
        let strips: Vec<_> = shot.strips(1, &sample(&data), 101).collect();
        assert_eq!(strips[0].value.data.len(), bytes);
        let back: Vec<u8> = strips.iter().flat_map(|s| s.value.data).copied().collect();
        assert_eq!(back, data);
        // The time of the line in which it starts. Nobody knows that for JPEG.
        let line = |i: usize| shot.line().map_or(0, |line| (i * bytes / line) as u64);
        for (i, strip) in strips.iter().enumerate() {
            assert_eq!(strip.at, Instant::from_millis(5_000 + line(i)));
        }
    }
}

type Camera<const BYTES: usize, const FRAME: usize> = Link<NoopRawMutex, BYTES, FRAME>;

/// A connection that takes `per_ms` bytes every millisecond.
struct Slow<'a> {
    bytes: &'a mut Vec<u8>,
    per_ms: usize,
}

impl ErrorType for Slow<'_> {
    type Error = Infallible;
}

impl Write for Slow<'_> {
    async fn write(&mut self, data: &[u8]) -> Result<usize, Infallible> {
        let n = data.len().min(self.per_ms);
        Timer::after(ms(1)).await;
        self.bytes.extend(&data[..n]);
        Ok(n)
    }

    async fn flush(&mut self) -> Result<(), Infallible> {
        Ok(())
    }
}

/// An image: its number, whether it is complete, and the data.
type Received = (u32, bool, Vec<u8>);

/// Puts together what arrived. Returns the pieces of each image, and what was read otherwise.
fn receive(wire: &[u8]) -> (Vec<Received>, Vec<f64>, u32) {
    let (mut images, mut numbers, mut dropped) = (Vec::<Received>::new(), vec![], 0);
    Receiver::new().feed(wire, |event| match &event {
        Event::Sample { channel, value, .. } if channel.name == "camera" => {
            let strip: Strip = postcard::from_bytes(value).unwrap();
            if images.last().is_none_or(|(n, ..)| *n != strip.image) {
                images.push((strip.image, false, vec![]));
            }
            let (_, complete, data) = images.last_mut().unwrap();
            assert_eq!(data.len(), strip.offset as usize);
            data.extend(strip.data);
            *complete = strip.last;
        }
        Event::Sample { .. } => match event.value() {
            Some(Value::Number(n)) => numbers.push(n),
            other => panic!("{other:?}"),
        },
        Event::Dropped(n) => dropped += n,
        Event::Missing(_) => panic!("frames got lost"),
        _ => {}
    });
    (images, numbers, dropped)
}

#[test]
fn every_kind_of_image_arrives_unchanged() {
    let _clock = CLOCK.lock();
    for pixels in ALL {
        let link = Camera::<8_192, 3_072>::new(1);
        let shot = Shot::new(320, 240, pixels);
        let tx = link.tx::<Strip>("camera").with(shot.codec());
        let data = picture(pixels, 320, 240);
        let mut bytes = vec![];
        let wire = Slow {
            bytes: &mut bytes,
            per_ms: 1_000,
        };
        let image = sample(&data);
        let sent = async {
            assert!(shot.send(3, &image, &tx, ms(100)).await);
            // The last ones are still in the buffer.
            Timer::after(ms(50)).await;
        };
        assert!(run_for(ms(1_000), pin!(select(link.run(wire), sent))).is_ready());
        assert_eq!(link.lost(), 0);
        let (images, _, dropped) = receive(&bytes);
        assert!(images == [(3, true, data)] && dropped == 0, "{pixels:?}");
    }
}

#[test]
fn a_slow_link_costs_images_but_no_readings() {
    let _clock = CLOCK.lock();
    let link = Camera::<8_192, 2_048>::new(1);
    let temperature = link.tx::<f32>("temperature");
    let shot = Shot::new(320, 240, Pixels::Gray);
    let tx = link.tx::<Strip>("camera").with(shot.codec());
    let data = picture(Pixels::Gray, 320, 240);
    let mut bytes = vec![];
    // An image has almost 40 KB after compression, so it takes 200 ms.
    let wire = Slow {
        bytes: &mut bytes,
        per_ms: 200,
    };
    let mut sent = 0;
    let camera = async {
        for number in 0..20 {
            let image = sample(&data);
            sent += u32::from(shot.send(number, &image, &tx, ms(5)).await);
            Timer::after(ms(20)).await;
        }
    };
    let readings = async {
        for i in 0..1_000_u16 {
            let now = Instant::now();
            temperature.send(&Sample::new(now, f32::from(i)));
            Timer::after(ms(1)).await;
        }
        Timer::after(ms(100)).await;
    };
    let all = select(link.run(wire), join(camera, readings));
    assert!(run_for(ms(10_000), pin!(all)).is_ready());

    let (images, numbers, _) = receive(&bytes);
    // Every single reading got through.
    let expected: Vec<f64> = (0..1_000).map(f64::from).collect();
    assert_eq!(numbers, expected);
    // Whatever was given up is counted once per image.
    let complete = images.iter().filter(|(_, complete, _)| *complete).count();
    assert_eq!(complete, sent as usize);
    assert_eq!(link.lost(), 20 - sent);
    assert!(link.lost() > 0, "the link was not slow enough");
}

#[test]
fn without_a_connection_it_gives_up_in_time() {
    let _clock = CLOCK.lock();
    let link = Camera::<4_096, 1_024>::new(1);
    let shot = Shot::new(320, 240, Pixels::Gray);
    let tx = link.tx::<Strip>("camera");
    let data = picture(Pixels::Gray, 320, 240);
    let image = sample(&data);
    let mut send = pin!(shot.send(1, &image, &tx, ms(50)));
    assert!(replay::run_until_stalled(send.as_mut()).is_pending());
    assert!(run_for(ms(48), send.as_mut()).is_pending());
    assert_eq!(run_for(ms(2), send), Poll::Ready(false));
    assert_eq!(link.lost(), 1);
    // The buffer still has room for a quarter of its size.
    let small = link.tx::<u8>("small");
    for i in 0..1_024 / 10 {
        small.send(&Sample::new(Instant::from_ticks(1), i as u8));
    }
    assert_eq!(link.lost(), 1);
}

#[test]
fn room_wakes_those_who_wait_for_it() {
    struct Woken(AtomicBool);
    impl Wake for Woken {
        fn wake(self: Arc<Self>) {
            self.0.store(true, Ordering::SeqCst);
        }
    }

    let _clock = CLOCK.lock();
    let link = Camera::<2_048, 512>::new(1);
    let tx = link.tx::<[u8; 32]>("numbers");
    let sample = Sample::new(Instant::from_ticks(1), [0; 32]);
    let mut wire = vec![];
    {
        // Two tasks, each with its own waker, as on a chip.
        let woken = [(); 2].map(|()| Arc::new(Woken(AtomicBool::new(false))));
        let wakers = woken.clone().map(Waker::from);
        while fits(&link, &tx, &sample) {}
        let mut offers = [(); 2].map(|()| Box::pin(tx.offer(&sample, ms(1_000))));
        for (offer, waker) in offers.iter_mut().zip(&wakers) {
            assert!(
                offer
                    .as_mut()
                    .poll(&mut Context::from_waker(waker))
                    .is_pending()
            );
        }
        // The clock for tests may wake them to make room for its timers.
        for w in &woken {
            w.0.store(false, Ordering::SeqCst);
        }
        let wire = Slow {
            bytes: &mut wire,
            per_ms: 1,
        };
        let _ = run_for(ms(300), pin!(link.run(wire)));
        assert!(woken.iter().all(|w| w.0.load(Ordering::SeqCst)));
        for (offer, waker) in offers.iter_mut().zip(&wakers) {
            let state = offer.as_mut().poll(&mut Context::from_waker(waker));
            assert_eq!(state, Poll::Ready(true));
        }
    }
    assert_eq!(link.lost(), 0);
}

/// Sends one if there is room, and returns whether there was.
fn fits(
    link: &Camera<2_048, 512>,
    tx: &LinkTx<'_, [u8; 32], Plain, NoopRawMutex, 2_048, 512, 16>,
    sample: &Sample<[u8; 32]>,
) -> bool {
    let lost = link.lost();
    let sent = replay::run_until_stalled(pin!(tx.offer(sample, ms(1_000)))).is_ready();
    assert_eq!(link.lost(), lost);
    sent
}

#[test]
fn strips_describe_themselves() {
    let strip = Strip {
        image: 300,
        width: 2,
        height: 1,
        pixels: Pixels::Rgb565,
        offset: 2,
        last: true,
        data: &[7, 8],
    };
    let bytes = postcard::to_allocvec(&strip).unwrap();
    // Devices and computers may run different versions, so this must not change.
    assert_eq!(bytes, [0xAC, 2, 2, 1, 2, 2, 1, 2, 7, 8]);
    assert_eq!(postcard::from_bytes::<Strip>(&bytes).unwrap(), strip);
    let value = Value::read(&Strip::SCHEMA.into(), &bytes).unwrap();
    let Value::Struct { name, fields } = value else {
        panic!("{value:?}")
    };
    assert_eq!(name, "Strip");
    assert_eq!(fields[6], ("data".into(), Value::Bytes(vec![7, 8])));
}

/// The size of an image in percent, by the size of the link's frames.
fn percent(pixels: Pixels, frame: usize) -> f64 {
    let shot = Shot::new(320, 240, pixels);
    let data = picture(pixels, 320, 240);
    let mut size = 0;
    for strip in shot.strips(1, &sample(&data), frame - 60) {
        let bytes = postcard::to_allocvec(&strip).unwrap();
        let mut to = vec![0; bytes.len() * 2 + 100];
        size += shot.codec().encode(&bytes, &mut to).unwrap() + 6;
    }
    100.0 * size as f64 / data.len() as f64
}

#[test]
fn it_reaches_the_documented_sizes() {
    // In frames of 512, 1536 and 3072 bytes.
    let documented = [
        (Pixels::Gray, [61.0, 51.0, 49.0]),
        (Pixels::Rgb, [61.0, 55.0, 50.0]),
        (Pixels::Rgb565, [80.0, 75.0, 73.0]),
        (Pixels::Yuyv, [62.0, 54.0, 51.0]),
    ];
    for (pixels, expected) in documented {
        for (frame, expected) in [512, 1_536, 3_072].into_iter().zip(expected) {
            let actual = percent(pixels, frame);
            assert!(
                (actual - expected).abs() < 1.0,
                "{pixels:?} {frame}: {actual}"
            );
        }
    }
}
