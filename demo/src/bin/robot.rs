//! A robot that drives in circles through a room with a laser scanner: `cargo run --bin robot`.
//!
//! To watch it, start this in the `view` folder: `cargo run -- tcp:127.0.0.1:9870`.
//!
//! The scanner turns 10 times per second while the robot drives at 1 m/s. Still, the walls
//! are straight in the viewer, because every point has its own time.

use std::{f32::consts::TAU, net::TcpListener};

use embassy_executor::Spawner;
use embassy_time::{Duration, Instant, Timer};
use robot::{Scanner, Twist};
use surf::{
    Pass, Rider, Sample, Source, launch,
    lidar::{Beam, Pose, Scan},
    link::Link,
    nalgebra::{Isometry2, Vector2},
    port::Port,
    stress::Rng,
    time::{Sampler, Sensor},
};

/// Beams per turn of the scanner, and how often there is one.
const BEAMS: u32 = 400;
const EVERY: Duration = Duration::from_micros(250);

/// Half the size of the room in meters, and pillars with their position and radius.
const ROOM: [f32; 2] = [4.0, 3.0];
const PILLARS: [[f32; 3]; 3] = [[2.8, 1.8, 0.3], [-2.5, 0.8, 0.2], [0.0, 0.0, 0.25]];

/// Where the viewer finds it.
const ADDRESS: &str = "127.0.0.1:9870";

static LINK: Link<16_384> = Link::new(1);

/// Where the robot is. A real one would ask its wheels or a filter.
fn place(at: Instant) -> Isometry2<f32> {
    let motion = Twist {
        forward: 1.0,
        left: 0.0,
        turning: 0.6,
    };
    let start = Isometry2::new(Vector2::new(0.0, -1.667), 0.0);
    // One circle takes 10.5 s.
    let circle = (TAU / motion.turning * 1e6) as u64;
    start * motion.after(Duration::from_micros(at.as_micros() % circle))
}

/// How far it is to the next thing in the direction of `angle`.
fn distance(robot: Isometry2<f32>, angle: f32) -> f32 {
    let at = robot.translation.vector;
    let ray = robot.rotation * Vector2::new(angle.cos(), angle.sin());
    let wall = |i: usize| (ROOM[i] * ray[i].signum() - at[i]) / ray[i];
    let pillar = |[x, y, radius]: [f32; 3]| {
        let to = Vector2::new(x, y) - at;
        let along = to.dot(&ray);
        let inside = radius * radius - (to.norm_squared() - along * along);
        if along > 0.0 && inside > 0.0 {
            along - inside.sqrt()
        } else {
            f32::INFINITY
        }
    };
    PILLARS
        .map(pillar)
        .into_iter()
        .fold(wall(0).min(wall(1)), f32::min)
}

/// Pretends to be the driver of a laser scanner with 1 cm of noise.
struct Lidar {
    next: Instant,
    beam: u32,
    noise: Rng,
}

impl Source for Lidar {
    type Item = Sample<Beam>;

    async fn next(&mut self) -> Sample<Beam> {
        let at = self.next;
        Timer::at(at).await;
        self.next += EVERY;
        self.beam = (self.beam + 1) % BEAMS;
        let angle = self.beam as f32 / BEAMS as f32 * TAU;
        let range = distance(place(at), angle) + 0.01 * self.noise.normal() as f32;
        let range = (range * 1_000.0) as u16;
        Sample::new(at, Beam { range, angle })
    }
}

/// Pretends to know where the robot is.
struct Position;

impl Sensor for Position {
    type Value = Pose;

    async fn read(&mut self) -> Pose {
        place(Instant::now()).into()
    }
}

#[embassy_executor::main]
async fn main(spawner: Spawner) {
    let lidar = Lidar {
        next: Instant::now(),
        beam: 0,
        noise: Rng::new(1),
    };
    launch!(spawner, scan[lidar: Lidar] = Rider::new(
        lidar,
        Scanner::<100>::new(0.001),
        LINK.tx("robot/lidar").with(Scan::<100>::CODEC),
    ));
    launch!(
        spawner,
        locate = Rider::new(
            Sampler::every(Duration::from_millis(20), Position),
            Pass,
            LINK.tx("robot")
        )
    );
    println!("The robot drives. Watch it with `cargo run -- tcp:127.0.0.1:9870` in `view`.");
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
