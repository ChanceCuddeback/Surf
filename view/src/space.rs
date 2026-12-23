//! Puts scans and clouds where they belong in space, although the scanner moves.

use std::collections::{HashMap, VecDeque};

use surf::link::Value;
use surf::nalgebra::{Isometry3, Point3, Quaternion, Translation3, UnitQuaternion};

use crate::{number, numbers};

/// How long points wait for the next pose, in seconds of the device.
const PATIENCE: f64 = 0.25;

/// Poses that are kept per channel.
const HISTORY: usize = 20_000;

/// Points that are ready to be drawn.
pub(crate) struct Picture {
    /// The channel and the number of the sector.
    pub path: String,
    /// When the last point was measured.
    pub time: f64,
    pub points: Vec<[f32; 3]>,
    /// From 0 to 1.
    pub brightness: Option<Vec<f32>>,
}

/// Points with their times, as the scanner saw them.
#[derive(Debug)]
struct Seen {
    path: String,
    end: f64,
    points: Vec<(f64, Point3<f64>)>,
    brightness: Option<Vec<f32>>,
}

/// The sectors of a turn.
#[derive(Debug)]
struct Turn {
    number: f64,
    /// How many there are, and how many the turn before had.
    sectors: usize,
    before: usize,
}

#[derive(Debug, Default)]
pub(crate) struct Space {
    poses: HashMap<String, VecDeque<(f64, Isometry3<f64>)>>,
    turns: HashMap<String, Turn>,
    waiting: VecDeque<Seen>,
}

/// Reads a `Pose`. `None` if it is something else.
pub(crate) fn pose(value: &Value) -> Option<Isometry3<f64>> {
    let Value::Struct { name, fields } = value else {
        return None;
    };
    let ("Pose", [(_, Value::List(position)), (_, Value::List(rotation))]) =
        (name.as_str(), &fields[..])
    else {
        return None;
    };
    let ([x, y, z], [i, j, k, w]) = (&numbers(position)?[..], &numbers(rotation)?[..]) else {
        return None;
    };
    let rotation = UnitQuaternion::try_new(Quaternion::new(*w, *i, *j, *k), 1e-6)?;
    let pose = Isometry3::from_parts(Translation3::new(*x, *y, *z), rotation);
    let finite = |v: &f64| v.is_finite();
    (pose.translation.vector.iter().all(finite) && rotation.coords.iter().all(finite))
        .then_some(pose)
}

/// The position between two poses, or the nearest one at the ends.
fn at(poses: &VecDeque<(f64, Isometry3<f64>)>, time: f64) -> Isometry3<f64> {
    let next = poses.partition_point(|(t, _)| *t <= time);
    match (next.checked_sub(1).map(|i| &poses[i]), poses.get(next)) {
        (Some((t0, a)), Some((t1, b))) => {
            let part = (time - t0) / (t1 - t0);
            // Fails only for opposite directions, where no way is the shortest.
            a.try_lerp_slerp(b, part, 1e-9).unwrap_or(*a)
        }
        (Some((_, pose)), None) | (None, Some((_, pose))) => *pose,
        (None, None) => Isometry3::identity(),
    }
}

/// The channels that `path` is below of, from the outside in.
fn parents(path: &str) -> impl Iterator<Item = &str> {
    path.match_indices('/').map(|(i, _)| &path[..i])
}

impl Space {
    /// Notes a pose, and returns where that is in space.
    pub(crate) fn moved(&mut self, path: &str, time: f64, pose: Isometry3<f64>) -> Isometry3<f64> {
        let poses = self.poses.entry(path.into()).or_default();
        let i = poses.partition_point(|(t, _)| *t <= time);
        poses.insert(i, (time, pose));
        if poses.len() > HISTORY {
            poses.pop_front();
        }
        self.place(path, time) * pose
    }

    /// Where the parent of `path` is.
    fn place(&self, path: &str, time: f64) -> Isometry3<f64> {
        let poses = parents(path).filter_map(|parent| self.poses.get(parent));
        poses.fold(Isometry3::identity(), |place, poses| {
            place * at(poses, time)
        })
    }

    /// Takes a `Scan` or `Cloud`. `None` if it is something else. Returns the sectors that the
    /// last turn had in excess, which are out of date.
    pub(crate) fn seen(
        &mut self,
        path: &str,
        time: f64,
        tick: f64,
        value: &Value,
    ) -> Option<Vec<String>> {
        let Value::Struct { name, fields } = value else {
            return None;
        };
        let (turn, end, points, brightness) = match (name.as_str(), &fields[..]) {
            ("Scan", [(_, turn), (_, duration), (_, Value::List(rows))]) => {
                let duration = number(duration)? * tick;
                let step = duration / rows.len().saturating_sub(1).max(1) as f64;
                let mut points = Vec::new();
                for (i, row) in rows.iter().enumerate() {
                    let Value::List(row) = row else { return None };
                    let [range, angle] = numbers(row)?[..] else {
                        return None;
                    };
                    if range > 0.0 {
                        let point = Point3::new(range * angle.cos(), range * angle.sin(), 0.0);
                        points.push((time + step * i as f64, point));
                    }
                }
                (number(turn)?, time + duration, points, None)
            }
            ("Cloud", [(_, turn), (_, Value::List(rows))]) => {
                let mut points = Vec::new();
                let mut brightness = Vec::new();
                for row in rows {
                    let Value::List(row) = row else { return None };
                    let row = numbers(row)?;
                    let [x, y, z, ref more @ ..] = row[..] else {
                        return None;
                    };
                    points.push((time, Point3::new(x, y, z)));
                    // Nobody knows the largest one, but most sensors use a byte.
                    brightness.extend(more.first().map(|b| (b / 255.0).clamp(0.0, 1.0) as f32));
                }
                let brightness = (brightness.len() == points.len()).then_some(brightness);
                (number(turn)?, time, points, brightness)
            }
            _ => return None,
        };
        let entry = self.turns.entry(path.into()).or_insert(Turn {
            number: turn,
            sectors: 0,
            before: 0,
        });
        let mut old = Vec::new();
        #[expect(clippy::float_cmp, reason = "both are whole numbers")]
        let another = entry.number != turn || turn == 0.0;
        if another {
            // Whatever was not replaced in the last turn is from the one before.
            old.extend((entry.sectors..entry.before).map(|i| format!("{path}/{i}")));
            (entry.before, entry.sectors, entry.number) = (entry.sectors, 0, turn);
        }
        let sector = entry.sectors;
        entry.sectors += 1;
        self.waiting.push_back(Seen {
            path: format!("{path}/{sector}"),
            end,
            points,
            brightness,
        });
        Some(old)
    }

    /// Everything whose place is known at `now`. With infinity, that is everything.
    pub(crate) fn ready(&mut self, now: f64) -> Vec<Picture> {
        let mut ready = Vec::new();
        let waiting = std::mem::take(&mut self.waiting);
        for seen in waiting {
            let known = |poses: &VecDeque<(f64, _)>| {
                // If there is still only one after a while, it does not move.
                let fixed = |t: f64| poses.len() == 1 && now - t >= PATIENCE;
                poses
                    .back()
                    .is_none_or(|(t, _)| *t >= seen.end || fixed(*t))
            };
            let settled = parents(&seen.path)
                .filter_map(|parent| self.poses.get(parent))
                .all(known);
            if now - seen.end < PATIENCE && !settled {
                self.waiting.push_back(seen);
                continue;
            }
            let place = |(time, point): &(f64, Point3<f64>)| {
                let point = self.place(&seen.path, *time) * point;
                [point.x as f32, point.y as f32, point.z as f32]
            };
            ready.push(Picture {
                points: seen.points.iter().map(place).collect(),
                time: seen.end,
                brightness: seen.brightness,
                path: seen.path,
            });
        }
        ready
    }
}
