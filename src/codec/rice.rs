#![expect(
    clippy::cast_possible_truncation,
    clippy::cast_possible_wrap,
    clippy::cast_sign_loss,
    reason = "this splits and joins bits, so cutting them off is the point"
)]

use super::Codec;

/// Compression for readings: numbers that are close to their neighbors.
///
/// It predicts each number from the ones before it and stores only the difference, in as few
/// bits as recent differences needed (adaptive Rice coding). Noise cannot be predicted, so
/// what remains is about the size of the noise. Nothing is lost.
///
/// It needs to know how the numbers are laid out. [`Batch`](crate::pack::Batch) and
/// [`Block`](crate::pack::Block) come with the right settings as `CODEC`. With wrong ones it
/// still works, but saves little.
///
/// It takes a few dozen bytes of memory, and handles one number at a time without any search.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Rice {
    /// Bytes per number: 1, 2 or 4.
    width: u8,
    /// How many numbers back the one to compare with is.
    stride: u8,
    /// Numbers per line of an image, or 0.
    line: u16,
    /// Bytes in front of the numbers, at most.
    before: u16,
}

/// Width, stride, line and size of the prefix.
const HEAD: usize = 6;
/// Longest run of ones. After it comes the number itself, which limits what bad luck costs.
const RUN: u32 = 24;
/// After this many numbers, the older ones count only half.
const WINDOW: u32 = 16;
/// Kinds of numbers that are tracked separately.
const KINDS: usize = 16;

impl Rice {
    /// Numbers of `width` bytes that are compared with the one `stride` numbers before.
    ///
    /// For a table with 3 columns, written row by row, the stride is 3.
    ///
    /// # Panics
    ///
    /// If `width` is not 1, 2 or 4, or if `stride` is zero.
    #[must_use]
    pub const fn new(width: u8, stride: u8) -> Self {
        assert!(matches!(width, 1 | 2 | 4), "numbers have 1, 2 or 4 bytes");
        assert!(stride > 0, "a number cannot be compared with itself");
        Self {
            width,
            stride,
            line: 0,
            before: 23,
        }
    }

    /// Says how many bytes can come in front of the numbers, such as a timestamp. The default
    /// is 23, which suits a [`Batch`](crate::pack::Batch).
    ///
    /// The numbers have to end where the data ends. A wrong figure costs some space and nothing
    /// else.
    #[must_use]
    pub const fn with_before(mut self, bytes: u16) -> Self {
        self.before = bytes;
        self
    }

    /// Also compares with the line above, for images with `line` numbers per line. For color
    /// images, the stride is the number of colors.
    #[must_use]
    pub const fn with_line(mut self, line: u16) -> Self {
        self.line = line;
        self
    }

    fn layout(self) -> Option<Layout> {
        let valid = matches!(self.width, 1 | 2 | 4) && self.stride > 0;
        valid.then_some(Layout {
            width: self.width.into(),
            bits: u32::from(self.width) * 8,
            stride: self.stride.into(),
            line: self.line.into(),
        })
    }
}

#[derive(Clone, Copy)]
struct Layout {
    width: usize,
    bits: u32,
    stride: usize,
    line: usize,
}

impl Layout {
    /// How many bytes at the start are copied as they are: at least `before`, and as many as
    /// it takes for whole rows to follow.
    const fn prefix(&self, size: usize, before: usize) -> usize {
        let row = self.width * self.stride;
        let least = if before < size { before } else { size };
        least + (size - least) % row
    }

    fn get(&self, numbers: &[u8], i: usize) -> u32 {
        let bytes = &numbers[i * self.width..][..self.width];
        bytes
            .iter()
            .rev()
            .fold(0, |n, byte| n << 8 | u32::from(*byte))
    }

    fn set(&self, numbers: &mut [u8], i: usize, value: u32) {
        let bytes = &mut numbers[i * self.width..][..self.width];
        bytes.copy_from_slice(&value.to_le_bytes()[..self.width]);
    }

    /// What number `i` probably is, judging by the ones before. `None` for the first ones.
    fn predict(&self, numbers: &[u8], i: usize) -> Option<u32> {
        let left = self.get(numbers, i.checked_sub(self.stride)?);
        if self.line == 0 {
            return Some(left);
        }
        let Some(corner) = i.checked_sub(self.line + self.stride) else {
            return Some(left);
        };
        // Follows edges in both directions, and slopes everywhere else.
        let up = self.get(numbers, i - self.line);
        let corner = self.get(numbers, corner);
        let (low, high) = (left.min(up), left.max(up));
        Some(if corner >= high {
            low
        } else if corner <= low {
            high
        } else {
            left.wrapping_add(up).wrapping_sub(corner)
        })
    }

    /// Turns a difference into a small number, whether it is positive or negative.
    const fn fold(&self, difference: u32) -> u32 {
        let unused = 32 - self.bits;
        let signed = ((difference << unused) as i32) >> unused;
        ((signed << 1) ^ (signed >> 31)) as u32
    }

    const fn unfold(folded: u32) -> u32 {
        (folded >> 1) ^ (folded & 1).wrapping_neg()
    }
}

/// How large the recent differences were.
#[derive(Clone, Copy)]
struct Recent {
    sum: u32,
    count: u32,
}

/// Differences that need this many bits are as good as random, and are written as they are.
const RANDOM: u32 = 27;

impl Recent {
    const START: Self = Self { sum: 0, count: 0 };

    /// How many bits to write as they are. The rest is written as a run of ones.
    const fn bits(self) -> u32 {
        if self.count == 0 {
            // Only a guess. After one number it is known better.
            return 5;
        }
        // The best size is a little below the average.
        let target = self.sum - self.sum / 3;
        let mut k = 0;
        while k < RANDOM && (self.count << k) < target {
            k += 1;
        }
        k
    }

    fn add(&mut self, folded: u32) {
        self.sum += folded.min(1 << RANDOM);
        self.count += 1;
        if self.count == WINDOW {
            self.sum /= 2;
            self.count /= 2;
        }
    }
}

struct Writer<'a> {
    to: &'a mut [u8],
    size: usize,
    pending: u64,
    bits: u32,
}

impl Writer<'_> {
    /// Writes the lowest `bits` bits of `value`, at most 32. `None` if there is no room.
    fn write(&mut self, value: u32, bits: u32) -> Option<()> {
        self.pending = self.pending << bits | u64::from(value) & ((1 << bits) - 1);
        self.bits += bits;
        while self.bits >= 8 {
            self.bits -= 8;
            *self.to.get_mut(self.size)? = (self.pending >> self.bits) as u8;
            self.size += 1;
        }
        Some(())
    }
}

struct Reader<'a> {
    from: &'a [u8],
    pending: u64,
    bits: u32,
}

impl Reader<'_> {
    fn read(&mut self, bits: u32) -> Option<u32> {
        while self.bits < bits {
            let (first, rest) = self.from.split_first()?;
            self.from = rest;
            self.pending = self.pending << 8 | u64::from(*first);
            self.bits += 8;
        }
        self.bits -= bits;
        Some((self.pending >> self.bits & ((1 << bits) - 1)) as u32)
    }
}

impl Codec for Rice {
    fn id(&self) -> u8 {
        2
    }

    fn encode(&self, data: &[u8], to: &mut [u8]) -> Option<usize> {
        let layout = self.layout()?;
        let prefix = layout.prefix(data.len(), self.before.into());
        let [c, d] = u16::try_from(prefix).ok()?.to_le_bytes();
        let (prefix, numbers) = data.split_at(prefix);
        let (head, to) = to.split_first_chunk_mut::<HEAD>()?;
        let [a, b] = self.line.to_le_bytes();
        *head = [self.width, self.stride, a, b, c, d];
        let (start, to) = to.split_at_mut_checked(prefix.len())?;
        start.copy_from_slice(prefix);

        let mut out = Writer {
            to,
            size: 0,
            pending: 0,
            bits: 0,
        };
        let mut recent = [Recent::START; KINDS];
        for i in 0..numbers.len() / layout.width {
            let number = layout.get(numbers, i);
            let Some(expected) = layout.predict(numbers, i) else {
                out.write(number, layout.bits)?;
                continue;
            };
            let recent = &mut recent[i % layout.stride % KINDS];
            let folded = layout.fold(number.wrapping_sub(expected));
            let k = recent.bits();
            let run = folded >> k;
            if k == RANDOM {
                out.write(folded, layout.bits)?;
            } else if run < RUN {
                // `run` ones and a zero.
                out.write((1 << (run + 1)) - 2, run + 1)?;
                out.write(folded, k)?;
            } else {
                out.write((1 << RUN) - 1, RUN)?;
                out.write(folded, layout.bits)?;
            }
            recent.add(folded);
        }
        // Fill up the last byte.
        out.write(0, 7)?;
        Some(HEAD + prefix.len() + out.size)
    }

    fn decode(&self, block: &[u8], to: &mut [u8]) -> Option<()> {
        // The settings of the sender count, not those of `self`.
        let (&[width, stride, a, b, c, d], block) = block.split_first_chunk::<HEAD>()?;
        let line = u16::from_le_bytes([a, b]);
        let layout = Self {
            width,
            stride,
            line,
            before: 0,
        }
        .layout()?;
        let prefix = u16::from_le_bytes([c, d]).into();
        let (start, numbers) = to.split_at_mut_checked(prefix)?;
        if !numbers.len().is_multiple_of(layout.width) {
            return None;
        }
        let (prefix, from) = block.split_at_checked(start.len())?;
        start.copy_from_slice(prefix);

        let mut input = Reader {
            from,
            pending: 0,
            bits: 0,
        };
        let mut recent = [Recent::START; KINDS];
        for i in 0..numbers.len() / layout.width {
            let Some(expected) = layout.predict(numbers, i) else {
                let number = input.read(layout.bits)?;
                layout.set(numbers, i, number);
                continue;
            };
            let recent = &mut recent[i % layout.stride % KINDS];
            let k = recent.bits();
            let mut run = 0;
            while k < RANDOM && run < RUN && input.read(1)? == 1 {
                run += 1;
            }
            let folded = if k < RANDOM && run < RUN {
                run << k | input.read(k)?
            } else {
                input.read(layout.bits)?
            };
            layout.set(numbers, i, expected.wrapping_add(Layout::unfold(folded)));
            recent.add(folded);
        }
        Some(())
    }
}
