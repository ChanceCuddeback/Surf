//! Compression for streams, with the algorithm of your choice.
//!
//! A [`Codec`] turns bytes into fewer bytes and back. Pick one per channel with
//! [`LinkTx::with`](crate::link::LinkTx::with), since what works depends on the data:
//!
//! - [`Rice`] for readings, scans and images. Put them into a [`Batch`](crate::pack::Batch) or
//!   a [`Block`](crate::pack::Block) first, because a single small sample has nothing to
//!   compare with.
//! - `Heatshrink` for text and values that repeat. It does little for noisy readings.
//!
//! To plug in another library, implement the trait for a type of your own and hand it to the
//! channel on the device and to the [`Receiver`](crate::link::Receiver) on the computer.

mod rice;

pub use rice::Rice;

/// Compresses and restores blocks of bytes.
///
/// Every block has to stand alone. Blocks can get lost on the way, so a codec must not
/// refer to earlier ones.
pub trait Codec {
    /// Identifies the algorithm in the stream. Use 128 to 255 for your own. The rest is
    /// reserved for this crate, and 0 means that a block is not compressed.
    ///
    /// Settings that the other side needs to know have to be part of the block, or of the id.
    fn id(&self) -> u8;

    /// Compresses `data` into `to` and returns the size, or `None` if it does not fit. It is
    /// then sent as it is.
    fn encode(&self, data: &[u8], to: &mut [u8]) -> Option<usize>;

    /// Restores a block into `to`, which has exactly the original size. Returns `None` if
    /// the block makes no sense. It must not panic, whatever the bytes are.
    fn decode(&self, block: &[u8], to: &mut [u8]) -> Option<()>;
}

/// No compression.
#[derive(Clone, Copy, Debug, Default)]
pub struct Plain;

impl Codec for Plain {
    fn id(&self) -> u8 {
        0
    }

    fn encode(&self, data: &[u8], to: &mut [u8]) -> Option<usize> {
        to.get_mut(..data.len())?.copy_from_slice(data);
        Some(data.len())
    }

    fn decode(&self, block: &[u8], to: &mut [u8]) -> Option<()> {
        (block.len() == to.len()).then(|| to.copy_from_slice(block))
    }
}

/// The Heatshrink algorithm, made for chips with little memory.
///
/// Good for text, status messages and values that repeat. It hardly shrinks noisy readings.
#[cfg(feature = "heatshrink")]
#[derive(Clone, Copy, Debug, Default)]
pub struct Heatshrink;

#[cfg(feature = "heatshrink")]
impl Codec for Heatshrink {
    fn id(&self) -> u8 {
        1
    }

    fn encode(&self, data: &[u8], to: &mut [u8]) -> Option<usize> {
        heatshrink::encoder::encode(data, to).ok().map(<[u8]>::len)
    }

    fn decode(&self, mut block: &[u8], to: &mut [u8]) -> Option<()> {
        // The simple function wants a larger buffer than the result, so do it in steps.
        let mut decoder = heatshrink::DefaultDecoder::new();
        let mut size = 0;
        while size < to.len() {
            // Offering it nothing would confuse it.
            let taken = match block {
                [] => 0,
                _ => decoder.sink(block).unwrap_or(0),
            };
            block = &block[taken..];
            let restored = decoder.poll(&mut to[size..]).ok()?.bytes_written();
            size += restored;
            if taken == 0 && restored == 0 {
                return None;
            }
        }
        Some(())
    }
}
