use crate::halt::SafeState;

/// Where a rider's input comes from: a sensor, a timer or a wave.
///
/// # Cancel safety
///
/// [`Merge`](crate::Merge) and [`Timeout`](crate::time::Timeout) drop the
/// `next` future when something else happens first. A source used with them must
/// not lose an item when that happens. The wave receivers, [`Ticks`] and
/// [`Replay`] all satisfy this.
///
/// [`Ticks`]: crate::time::Ticks
/// [`Replay`]: crate::replay::Replay
pub trait Source {
    /// What this source yields.
    type Item;

    /// Waits for the next item.
    async fn next(&mut self) -> Self::Item;
}

/// The logic of a rider: an operator or a decision.
///
/// It is deliberately synchronous and has no access to a clock or a peripheral.
/// Everything it needs arrives in `input`. Return `None` to emit nothing, for
/// example while a window is still filling.
pub trait Ride<In> {
    /// What this logic emits.
    type Out;

    /// Handles one input.
    fn ride(&mut self, input: In) -> Option<Self::Out>;
}

/// Where a rider's output goes: a wave, an actuator or storage.
pub trait Sink<T> {
    /// Delivers one item. A slow sink delays only its own rider.
    async fn put(&mut self, item: T);
}

/// A node: an input, some logic and an output, all injected.
#[derive(Debug)]
#[doc(alias = "node")]
pub struct Rider<I, R, O> {
    pub(crate) input: I,
    pub(crate) logic: R,
    pub(crate) output: O,
}

impl<I, R, O> Rider<I, R, O>
where
    I: Source,
    R: Ride<I::Item>,
    O: Sink<R::Out>,
{
    /// Builds a rider from its three parts.
    pub const fn new(input: I, logic: R, output: O) -> Self {
        Self {
            input,
            logic,
            output,
        }
    }

    /// Handles exactly one input, delivering the output if there is one.
    pub async fn step(&mut self) {
        let input = self.input.next().await;
        if let Some(out) = self.logic.ride(input) {
            self.output.put(out).await;
        }
    }

    /// Rides forever.
    pub async fn run(mut self) -> ! {
        loop {
            self.step().await;
        }
    }
}

/// Logic that forwards its input unchanged.
#[derive(Clone, Copy, Debug, Default)]
pub struct Pass;

impl<T> Ride<T> for Pass {
    type Out = T;

    fn ride(&mut self, input: T) -> Option<T> {
        Some(input)
    }
}

/// Logic made from a closure. See [`ride_fn`].
#[derive(Clone, Copy, Debug)]
pub struct RideFn<F>(F);

/// Turns a closure into logic.
///
/// ```
/// use surf::{ride_fn, Ride};
///
/// let mut evens = ride_fn(|n: u32| (n % 2 == 0).then_some(n));
/// assert_eq!(evens.ride(3), None);
/// assert_eq!(evens.ride(4), Some(4));
/// ```
pub const fn ride_fn<In, Out, F: FnMut(In) -> Option<Out>>(f: F) -> RideFn<F> {
    RideFn(f)
}

impl<In, Out, F: FnMut(In) -> Option<Out>> Ride<In> for RideFn<F> {
    type Out = Out;

    fn ride(&mut self, input: In) -> Option<Out> {
        (self.0)(input)
    }
}

/// Two pieces of logic run back to back in one rider. See [`RideExt::then`].
#[derive(Clone, Copy, Debug)]
pub struct Then<A, B> {
    first: A,
    second: B,
}

impl<In, A: Ride<In>, B: Ride<A::Out>> Ride<In> for Then<A, B> {
    type Out = B::Out;

    fn ride(&mut self, input: In) -> Option<B::Out> {
        self.second.ride(self.first.ride(input)?)
    }
}

/// Combinators for logic.
pub trait RideExt: Sized {
    /// Feeds this logic's output into `next`, without a wave or a second task.
    fn then<B>(self, next: B) -> Then<Self, B> {
        Then {
            first: self,
            second: next,
        }
    }

    /// Puts this logic in front of an output, which makes another output.
    ///
    /// Use it where a [`Sink`] is wanted, but the items still need a decision. Nothing waits in a
    /// wave in between, so nothing can get lost there:
    ///
    /// ```
    /// use surf::{RideExt, Sink, ride_fn, replay::Collect};
    ///
    /// let mut large = vec![];
    /// let mut output = ride_fn(|n: u32| (n > 9).then_some(n)).put_into(Collect(&mut large));
    /// embassy_futures::block_on(async {
    ///     output.put(4).await;
    ///     output.put(12).await;
    /// });
    /// assert_eq!(large, [12]);
    /// ```
    fn put_into<O>(self, output: O) -> PutInto<Self, O> {
        PutInto {
            logic: self,
            output,
        }
    }
}

impl<R> RideExt for R {}

/// An output with logic in front. See [`RideExt::put_into`].
#[derive(Clone, Copy, Debug)]
pub struct PutInto<R, O> {
    logic: R,
    output: O,
}

impl<T, R: Ride<T>, O: Sink<R::Out>> Sink<T> for PutInto<R, O> {
    async fn put(&mut self, item: T) {
        if let Some(out) = self.logic.ride(item) {
            self.output.put(out).await;
        }
    }
}

impl<R, O: SafeState> SafeState for PutInto<R, O> {
    async fn make_safe(&mut self) {
        self.output.make_safe().await;
    }
}

/// Delivers to both sinks, one after the other.
impl<T: Clone, A: Sink<T>, B: Sink<T>> Sink<T> for (A, B) {
    async fn put(&mut self, item: T) {
        self.0.put(item.clone()).await;
        self.1.put(item).await;
    }
}

#[cfg(feature = "black-box")]
mod memory {
    use super::{Pass, RideFn, Then};
    use crate::black_box::Memory;

    impl Memory for Pass {
        type State = ();

        fn state(&self) {}

        fn restore(&mut self, (): ()) {}
    }

    impl<F> Memory for RideFn<F> {
        type State = ();

        fn state(&self) {
            const { super::assert_no_captures::<F>() }
        }

        fn restore(&mut self, (): ()) {}
    }

    impl<A: Memory, B: Memory> Memory for Then<A, B> {
        type State = (A::State, B::State);

        fn state(&self) -> Self::State {
            (self.first.state(), self.second.state())
        }

        fn restore(&mut self, (first, second): Self::State) {
            self.first.restore(first);
            self.second.restore(second);
        }
    }
}

/// A closure that captures something may remember things, and nobody can look inside.
#[cfg(feature = "black-box")]
pub(crate) const fn assert_no_captures<F>() {
    assert!(
        size_of::<F>() == 0,
        "a closure that captures variables cannot be recorded, because it may have memory. \
         Write a type with `Ride` and `Memory` instead"
    );
}
