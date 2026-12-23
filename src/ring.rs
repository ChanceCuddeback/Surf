//! A buffer of records that makes room by dropping the oldest.

/// Each record starts with its channel, and its length with the kind in the lowest bit.
pub(crate) const FRAME: usize = 3;
pub(crate) const CHECKPOINT: u16 = 1;

pub(crate) fn frame(channel: u8, kind: u16, length: usize) -> Option<[u8; FRAME]> {
    let length = u16::try_from(length).ok().filter(|l| *l < 1 << 15)?;
    let [a, b] = (length << 1 | kind).to_le_bytes();
    Some([channel, a, b])
}

/// The channel, kind and length that a frame states.
pub(crate) const fn unframe(frame: [u8; FRAME]) -> (u8, u16, usize) {
    let [channel, a, b] = frame;
    let word = u16::from_le_bytes([a, b]);
    (channel, word & 1, (word >> 1) as usize)
}

pub(crate) struct Ring<const BYTES: usize> {
    bytes: [u8; BYTES],
    start: usize,
    pub(crate) length: usize,
    pub(crate) lost: u32,
    pub(crate) from_start: bool,
    pub(crate) frozen: bool,
    /// Counts how often it was emptied, so that whoever writes into it can notice.
    pub(crate) run: u32,
}

impl<const BYTES: usize> Ring<BYTES> {
    pub(crate) const fn new() -> Self {
        Self {
            bytes: [0; BYTES],
            start: 0,
            length: 0,
            lost: 0,
            from_start: true,
            frozen: false,
            run: 0,
        }
    }

    /// Copies out of the ring, starting `offset` bytes after the oldest one.
    pub(crate) fn read(&self, offset: usize, to: &mut [u8]) {
        let from = (self.start + offset) % BYTES;
        let first = to.len().min(BYTES - from);
        let (a, b) = to.split_at_mut(first);
        a.copy_from_slice(&self.bytes[from..from + first]);
        b.copy_from_slice(&self.bytes[..b.len()]);
    }

    fn append(&mut self, data: &[u8]) {
        let to = (self.start + self.length) % BYTES;
        let (a, b) = data.split_at(data.len().min(BYTES - to));
        self.bytes[to..to + a.len()].copy_from_slice(a);
        self.bytes[..b.len()].copy_from_slice(b);
        self.length += data.len();
    }

    pub(crate) fn push(&mut self, frame: [u8; FRAME], data: &[u8]) -> bool {
        let needed = FRAME + data.len();
        if self.frozen || needed > BYTES {
            return false;
        }
        // Whole records make room, so that the oldest byte always starts one.
        while BYTES - self.length < needed {
            self.drop_oldest();
            self.from_start = false;
        }
        self.append(&frame);
        self.append(data);
        true
    }

    /// The channel and size of the oldest record.
    pub(crate) fn oldest(&self) -> Option<(u8, usize)> {
        if self.length == 0 {
            return None;
        }
        let mut oldest = [0; FRAME];
        self.read(0, &mut oldest);
        let (channel, _, length) = unframe(oldest);
        Some((channel, length))
    }

    pub(crate) fn drop_oldest(&mut self) {
        if let Some((_, length)) = self.oldest() {
            self.start = (self.start + FRAME + length) % BYTES;
            self.length -= FRAME + length;
        }
    }
}
