//! A simulated rig. It has a clock and a memory, like a real one.

use core::cell::Cell;

use embassy_sync::blocking_mutex::{Mutex, raw::CriticalSectionRawMutex};
use embassy_time::Instant;
use skeg::sim::rk4;
use surf::{Sample, Sink, halt::SafeState, nalgebra::Vector1, time::Sensor};

use crate::{Cart, FORCE, Reading, STEPS, State};

/// The simulation moves in steps of 2 ms.
const STEP: u64 = 2_000;

#[derive(Clone, Copy)]
struct World {
    state: State<f32>,
    /// What the motor does, in N.
    motor: f32,
    /// What somebody else does to the cart, in N.
    push: f32,
    /// Whether the encoders answer.
    plugged_in: bool,
    /// The time of `state`, in µs.
    at: u64,
}

/// A cart on a rail with a pendulum on it, a motor and two encoders.
///
/// It moves by itself as time passes, whether or not somebody looks.
pub struct Rig {
    cart: Cart,
    world: Mutex<CriticalSectionRawMutex, Cell<World>>,
}

impl core::fmt::Debug for Rig {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("Rig")
            .field("cart", &self.cart)
            .finish_non_exhaustive()
    }
}

impl Rig {
    /// A rig in the middle of its rail, with an upright pendulum.
    #[must_use]
    pub const fn new(cart: Cart) -> Self {
        Self {
            cart,
            world: Mutex::new(Cell::new(World {
                state: State::new(0.0, 0.0, 0.0, 0.0),
                motor: 0.0,
                push: 0.0,
                plugged_in: true,
                at: 0,
            })),
        }
    }

    /// Lets the world catch up with the clock, and then does something with it.
    ///
    /// It computes without holding up interrupts, because that takes a small chip milliseconds. So use it
    /// from riders on one executor only.
    fn with<R>(&self, f: impl FnOnce(&mut World) -> R) -> R {
        let now = Instant::now().as_micros();
        let mut world = self.world.lock(Cell::get);
        // Until the first look, nothing happens.
        if world.at == 0 {
            world.at = now;
        }
        while world.at < now {
            let step = STEP.min(now - world.at);
            let force = world.motor + world.push;
            world.state = rk4(
                |state| self.cart.rates(state, force),
                &world.state,
                step as f32 * 1e-6,
            );
            world.at += step;
        }
        let result = f(&mut world);
        self.world.lock(|all| all.set(world));
        result
    }

    /// Puts cart and pendulum somewhere by hand, and lets go.
    pub fn place(&self, state: State<f32>) {
        self.with(|world| world.state = state);
    }

    /// Where everything really is. Only a simulation can tell.
    pub fn truth(&self) -> State<f32> {
        self.with(|world| world.state)
    }

    /// What the motor does at present, in N.
    pub fn force(&self) -> f32 {
        self.with(|world| world.motor)
    }

    /// Pushes the cart with a force in N, until this is called with 0.
    pub fn push(&self, force: f32) {
        self.with(|world| world.push = force);
    }

    /// Pulls the plug of the encoders. They do not answer from now on.
    pub fn unplug(&self) {
        self.with(|world| world.plugged_in = false);
    }

    /// Both encoders.
    pub const fn encoders(&'static self) -> Encoders {
        Encoders(self)
    }

    /// The motor.
    pub const fn motor(&'static self) -> Motor {
        Motor(self)
    }
}

/// The encoders of a [`Rig`]. They count whole [`STEPS`].
#[derive(Clone, Copy, Debug)]
pub struct Encoders(&'static Rig);

impl Sensor for Encoders {
    type Value = Reading;

    async fn read(&mut self) -> Reading {
        let state = self.0.with(|world| world.plugged_in.then_some(world.state));
        let Some(state) = state else {
            // A driver that waits for an answer.
            return core::future::pending().await;
        };
        count([state[0], state[2]])
    }
}

/// What encoders make of a position and an angle.
#[must_use]
pub fn count(exact: [f32; 2]) -> Reading {
    let [position, angle] = exact;
    // To the nearest one. Adding half a step and cutting off would need `floor`, which `core` lacks.
    let round = |x: f32, step: f32| {
        let counts = x / step;
        (counts + if counts < 0.0 { -0.5 } else { 0.5 }) as i32 as f32 * step
    };
    Reading::new(round(position, STEPS[0]), round(angle, STEPS[1]))
}

/// The motor of a [`Rig`].
#[derive(Clone, Copy, Debug)]
pub struct Motor(&'static Rig);

impl Sink<Sample<Vector1<f32>>> for Motor {
    async fn put(&mut self, force: Sample<Vector1<f32>>) {
        let force = force.value[0].clamp(-FORCE, FORCE);
        self.0.with(|world| world.motor = force);
    }
}

impl SafeState for Motor {
    /// Off. The cart rolls out, and the pendulum falls.
    async fn make_safe(&mut self) {
        self.0.with(|world| world.motor = 0.0);
    }
}
