//! Conversions to smaller integers for sizes and counts.
//!
//! Every caller has a limit that makes them exact, most of them checked by the compiler. If one of
//! them were wrong, the result would be the largest number, and not one that wrapped around and
//! looks right.

#[cfg(feature = "stream")]
pub(crate) fn to_u8(count: usize) -> u8 {
    u8::try_from(count).unwrap_or(u8::MAX)
}

#[cfg(feature = "stream")]
pub(crate) fn to_u16(count: usize) -> u16 {
    u16::try_from(count).unwrap_or(u16::MAX)
}

pub(crate) fn to_u32(count: usize) -> u32 {
    u32::try_from(count).unwrap_or(u32::MAX)
}
