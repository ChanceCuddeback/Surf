use crate::{Ride, Sample};

/// Logic that changes the value of a sample and nothing else. See [`map`].
#[derive(Clone, Copy, Debug)]
pub struct Map<F>(F);

/// Changes every value with `f`. The timestamp and its error stay as they are.
///
/// ```
/// use embassy_time::Instant;
/// use surf::{Ride, Sample, ops::map};
///
/// let mut fahrenheit = map(|celsius: f32| celsius * 1.8 + 32.0);
/// let reading = Sample::new(Instant::from_millis(5), 100.0);
/// assert_eq!(fahrenheit.ride(reading), Some(Sample::new(Instant::from_millis(5), 212.0)));
/// ```
///
/// To leave some samples out, use [`ride_fn`](crate::ride_fn).
pub const fn map<T, U, F: FnMut(T) -> U>(f: F) -> Map<F> {
    Map(f)
}

impl<T, U, F: FnMut(T) -> U> Ride<Sample<T>> for Map<F> {
    type Out = Sample<U>;

    fn ride(&mut self, input: Sample<T>) -> Option<Sample<U>> {
        Some(input.map(&mut self.0))
    }
}

#[cfg(feature = "black-box")]
impl<F> crate::black_box::Memory for Map<F> {
    type State = ();

    fn state(&self) {
        const { crate::rider::assert_no_captures::<F>() }
    }

    fn restore(&mut self, (): ()) {}
}
