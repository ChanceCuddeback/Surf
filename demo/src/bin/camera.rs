//! A camera that films a ball: `cargo run --bin camera`.
//!
//! To watch it, start this in the `view` folder: `cargo run -- tcp:127.0.0.1:9870`.
//!
//! Like most small cameras, it exposes one line after the other. So the ball is a little
//! slanted while it is fast.

use std::net::TcpListener;

use embassy_executor::Spawner;
use embassy_time::{Duration, Instant, Ticker};
use surf::{
    Sample,
    camera::{Pixels, Shot, Strip},
    link::Link,
    port::Port,
    stress::Rng,
};

const WIDTH: u16 = 320;
const HEIGHT: u16 = 240;
const LINE_TIME: Duration = Duration::from_micros(100);
const SHOT: Shot = Shot::new(WIDTH, HEIGHT, Pixels::Gray).with_line_time(LINE_TIME);

/// Where the viewer finds it.
const ADDRESS: &str = "127.0.0.1:9870";

/// With frames of 3 KB, a strip has 9 lines.
static LINK: Link<16_384, 3_072> = Link::new(1);

/// Where the ball is after `t` seconds, in pixels.
fn ball(t: f32) -> [f32; 2] {
    let bounce = |way: f32, size: f32| {
        let size = size - 60.0;
        30.0 + size - (way % (2.0 * size) - size).abs()
    };
    [
        bounce(400.0 * t, WIDTH.into()),
        bounce(130.0 * t, HEIGHT.into()),
    ]
}

/// Pretends to expose an image that starts now, line by line.
fn capture(image: &mut [u8], noise: &mut Rng) -> Instant {
    let start = Instant::now();
    for (y, line) in (0..).zip(image.chunks_mut(WIDTH.into())) {
        let at = (start + LINE_TIME * y).as_micros() as f32 / 1e6;
        let [ball_x, ball_y] = ball(at);
        let y = y as f32;
        for (x, pixel) in (0_u16..).map(f32::from).zip(line) {
            let from_ball = (x - ball_x).hypot(y - ball_y);
            let light = if from_ball < 30.0 {
                235.0 - 2.5 * from_ball
            } else {
                40.0 + 0.2 * x + 0.15 * y
            };
            *pixel = (light + 2.0 * noise.normal() as f32) as u8;
        }
    }
    start
}

#[embassy_executor::task]
async fn film() {
    let tx = LINK.tx::<Strip>("camera").with(SHOT.codec());
    let mut image = vec![0; usize::from(WIDTH) * usize::from(HEIGHT)];
    let mut noise = Rng::new(1);
    let mut ticker = Ticker::every(Duration::from_millis(66));
    let mut number = 0_u32;
    loop {
        let start = capture(&mut image, &mut noise);
        let image = Sample::new(start, &image[..]);
        // If the link is too slow for the rest of this image, the next one gets its chance.
        SHOT.send(number, &image, &tx, Duration::from_millis(50))
            .await;
        number = number.wrapping_add(1);
        ticker.next().await;
    }
}

#[embassy_executor::main]
async fn main(spawner: Spawner) {
    spawner.spawn(film().unwrap());
    println!("The camera runs. Watch it with `cargo run -- tcp:127.0.0.1:9870` in `view`.");
    match TcpListener::bind(ADDRESS).and_then(Port::listen) {
        Ok(port) => {
            println!("streaming to {ADDRESS}");
            LINK.run(port.split().0).await;
        }
        Err(error) => {
            eprintln!("not streaming, because {ADDRESS} is not available: {error}");
        }
    }
}
