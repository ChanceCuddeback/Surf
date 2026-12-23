//! Keep recordings in flash, so that they survive a reset.
//!
//! ```no_run
//! # use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
//! # use embedded_io_async::Write;
//! # use embedded_storage_async::nor_flash::MultiwriteNorFlash;
//! # use surf::{black_box::BlackBox, flash::{FlashError, Shelf}, halt::Halt};
//! # static BLACK_BOX: BlackBox<CriticalSectionRawMutex, 16_384> = BlackBox::new(7);
//! # static HALT: Halt<CriticalSectionRawMutex, (), 1> = Halt::new();
//! # async fn save<F: MultiwriteNorFlash>(flash: F, mut uart: impl Write) -> Result<(), FlashError<F::Error>> {
//! let mut shelf: Shelf<_> = Shelf::new(flash, 0x10_0000..0x11_0000);
//!
//! HALT.tripped().await;
//! BLACK_BOX.freeze();
//! let id = shelf.save(BLACK_BOX.image().unwrap()).await?;
//!
//! // After the reset, send it to a computer:
//! if let Some(saved) = shelf.newest().await? {
//!     shelf.read(saved.id, async |bytes| uart.write_all(bytes).await.unwrap()).await?;
//! }
//! # Ok(())
//! # }
//! ```
//!
//! The power may fail at any moment while saving. A recording then counts as saved only if
//! all of it is there. The newest one from before is never touched, because there has to be
//! room for two. Older ones are overwritten when their space is needed.
//!
//! The flash itself is managed by the `sequential-storage` crate, which also spreads the
//! wear. Works with any driver that implements the `embedded-storage-async` traits.

use core::ops::Range;

use embassy_sync::blocking_mutex::raw::RawMutex;
use embedded_storage_async::nor_flash::NorFlash;
use sequential_storage::{
    cache::{Cache, Uncached},
    queue::{QueueConfig, QueueStorage},
};

use crate::black_box::Image;
use crate::opaque::opaque;

/// Recording, position and number of pieces.
const LABEL: usize = 4 + 2 + 2;

/// Some flash drivers need aligned buffers.
#[repr(align(32))]
struct Piece<const PIECE: usize>([u8; PIECE]);

/// A recording that is completely in flash.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Saved {
    /// Its number. Newer ones have higher numbers.
    pub id: u32,
    /// Its size in bytes.
    pub size: usize,
}

/// Why flash could not be used.
#[derive(thiserror::Error, Debug, PartialEq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[non_exhaustive]
pub enum FlashError<E> {
    /// The recording is so large that saving it could destroy the one before. Use a larger
    /// part of the flash or a smaller buffer.
    #[error("the recording is too large for this part of the flash")]
    TooLarge,
    /// The storage failed.
    #[error("the flash storage failed")]
    Storage(#[from] sequential_storage::Error<E>),
}

/// A part of the flash that holds recordings. See the [module docs](self).
///
/// They are written in pieces of `PIECE` bytes, which needs a buffer of that size on the
/// stack. A piece must fit into one erase page.
pub struct Shelf<S: NorFlash, const PIECE: usize = 256> {
    queue: QueueStorage<S, Cache<Uncached, Uncached, Uncached>>,
}

opaque!([S: NorFlash, const PIECE: usize] Shelf<S, PIECE> as "Shelf");

/// Puts pieces together again and notices when some are missing.
#[derive(Default)]
struct Assembly {
    id: u32,
    next: u16,
    size: usize,
    /// The highest number seen, even of a recording that is not complete.
    highest: Option<u32>,
}

impl Assembly {
    /// Adds a piece. Returns its recording if this was the last one missing.
    fn add(&mut self, piece: &[u8]) -> Option<Saved> {
        let (label, data) = piece.split_first_chunk::<LABEL>()?;
        let [a, b, c, d, e, f, g, h] = *label;
        let id = u32::from_le_bytes([a, b, c, d]);
        let (index, pieces) = (u16::from_le_bytes([e, f]), u16::from_le_bytes([g, h]));
        self.highest = self.highest.max(Some(id));
        if index == 0 {
            (self.id, self.next, self.size) = (id, 0, 0);
        }
        if id != self.id || index != self.next {
            // Its beginning is gone. No later piece can match either.
            self.next = u16::MAX;
            return None;
        }
        self.next += 1;
        self.size += data.len();
        (self.next == pieces).then_some(Saved {
            id,
            size: self.size,
        })
    }
}

impl<S: NorFlash, const PIECE: usize> Shelf<S, PIECE> {
    const DATA: usize = {
        assert!(PIECE > LABEL, "a piece must hold more than its label");
        PIECE - LABEL
    };

    /// Uses `range` of the flash, given as addresses. What was saved there before is kept.
    ///
    /// # Panics
    ///
    /// If the range does not start and end at the edge of an erase page.
    pub const fn new(flash: S, range: Range<u32>) -> Self {
        Self {
            queue: QueueStorage::new(flash, QueueConfig::new(range), Cache::new_uncached()),
        }
    }

    /// The largest recording that fits, in bytes.
    pub fn capacity(&self) -> usize {
        let word = S::WRITE_SIZE.max(S::READ_SIZE);
        let overhead = QueueStorage::<S, Cache<Uncached, Uncached, Uncached>>::item_overhead_size();
        let piece = overhead as usize + PIECE.next_multiple_of(word);
        let pieces_per_page = (S::ERASE_SIZE - 2 * word) / piece;
        let range = self.queue.flash_range();
        let pages = (range.end - range.start) as usize / S::ERASE_SIZE;
        // Room for two. Each can start in the middle of a page that others have used.
        let pieces = pages.saturating_sub(2) / 2 * pieces_per_page;
        pieces.min(usize::from(u16::MAX) - 1) * Self::DATA
    }

    /// Goes through all pieces, oldest first.
    async fn scan(
        &mut self,
        mut each: impl AsyncFnMut(&[u8], Option<Saved>),
    ) -> Result<Assembly, FlashError<S::Error>> {
        let mut assembly = Assembly::default();
        let mut buffer = Piece([0; PIECE]);
        let mut pieces = self.queue.iter().await?;
        while let Some(piece) = pieces.next(&mut buffer.0).await? {
            let complete = assembly.add(&piece);
            each(&piece, complete).await;
        }
        Ok(assembly)
    }

    /// Saves a recording and returns its number.
    ///
    /// # Errors
    ///
    /// [`FlashError::TooLarge`] if the recording does not fit, and [`FlashError::Storage`] if the
    /// flash fails.
    pub async fn save<M: RawMutex, const BYTES: usize, const RECORD: usize>(
        &mut self,
        mut image: Image<'_, M, BYTES, RECORD>,
    ) -> Result<u32, FlashError<S::Error>> {
        if image.size() > self.capacity() {
            return Err(FlashError::TooLarge);
        }
        let highest = self.scan(async |_, _| {}).await?.highest;
        let id = highest.map_or(0, |id| id.wrapping_add(1));
        let pieces = image.size().div_ceil(Self::DATA);
        let pieces = u16::try_from(pieces).map_err(|_| FlashError::TooLarge)?;
        let mut buffer = Piece([0; PIECE]);
        for index in 0..pieces {
            let (label, data) = buffer.0.split_at_mut(LABEL);
            label[..4].copy_from_slice(&id.to_le_bytes());
            label[4..6].copy_from_slice(&index.to_le_bytes());
            label[6..].copy_from_slice(&pieces.to_le_bytes());
            let length = LABEL + image.read(data);
            self.queue.push(&buffer.0[..length], true).await?;
        }
        Ok(id)
    }

    /// Calls `each` for every complete recording, oldest first.
    ///
    /// # Errors
    ///
    /// [`FlashError::Storage`] if the flash fails.
    pub async fn list(&mut self, mut each: impl FnMut(Saved)) -> Result<(), FlashError<S::Error>> {
        let visit = async |_: &[u8], complete: Option<Saved>| {
            if let Some(saved) = complete {
                each(saved);
            }
        };
        self.scan(visit).await.map(drop)
    }

    /// The newest complete recording.
    ///
    /// # Errors
    ///
    /// [`FlashError::Storage`] if the flash fails.
    pub async fn newest(&mut self) -> Result<Option<Saved>, FlashError<S::Error>> {
        let mut newest = None;
        self.list(|saved| newest = Some(saved)).await?;
        Ok(newest)
    }

    /// Hands out the bytes of recording `id` piece by piece, for
    /// [`Recording::parse`](crate::black_box::Recording::parse).
    ///
    /// Use it only for recordings that [`list`](Self::list) or [`newest`](Self::newest) gave
    /// you. Others can be incomplete, which `parse` would notice.
    ///
    /// # Errors
    ///
    /// [`FlashError::Storage`] if the flash fails.
    pub async fn read(
        &mut self,
        id: u32,
        mut each: impl AsyncFnMut(&[u8]),
    ) -> Result<(), FlashError<S::Error>> {
        let visit = async |piece: &[u8], _| {
            if let Some((label, data)) = piece.split_first_chunk::<LABEL>()
                && label[..4] == id.to_le_bytes()
            {
                each(data).await;
            }
        };
        self.scan(visit).await.map(drop)
    }

    /// Erases all recordings.
    ///
    /// # Errors
    ///
    /// [`FlashError::Storage`] if the flash fails.
    pub async fn erase(&mut self) -> Result<(), FlashError<S::Error>> {
        Ok(self.queue.erase_all().await?)
    }

    /// Gives back the flash.
    pub fn release(self) -> S {
        self.queue.destroy().0
    }
}
