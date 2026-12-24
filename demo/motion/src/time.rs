use num_traits::float::FloatCore;

/// Whole microseconds. Sums of small steps stay exact in these, but not in `f32`.
pub(crate) fn micros<T: FloatCore>(seconds: T) -> u64 {
    let million = T::from(1_000_000_u32).unwrap_or_else(T::max_value);
    // Not a number is no time, and what does not fit is forever.
    let micros = (seconds * million).round().max(T::zero());
    micros.to_u64().unwrap_or(u64::MAX)
}

#[cfg(test)]
mod tests {
    use super::micros;

    #[test]
    fn whole_microseconds_survive_single_precision() {
        for n in 0..=1_000_000_u32 {
            assert_eq!(micros(n as f32 / 1e6), u64::from(n));
        }
    }

    #[test]
    fn what_is_no_time_is_zero_and_what_does_not_fit_is_forever() {
        assert_eq!([-1.0, f32::NAN].map(micros), [0, 0]);
        assert_eq!([f32::MAX, f32::INFINITY].map(micros), [u64::MAX; 2]);
    }
}
