use embassy_futures::select::{Either, select};

use crate::Source;

/// One source made from two, so a rider can react to several inputs.
///
/// Items arrive as [`Either`], in the order they become ready. When both are
/// ready the inputs take turns, so a busy one cannot starve the other. Nest
/// merges for more than two inputs.
///
/// Both sources must be cancel safe. See [`Source`].
#[derive(Debug)]
pub struct Merge<A, B> {
    a: A,
    b: B,
    b_first: bool,
}

impl<A: Source, B: Source> Merge<A, B> {
    /// Merges two sources.
    pub const fn new(a: A, b: B) -> Self {
        Self {
            a,
            b,
            b_first: false,
        }
    }
}

impl<A: Source, B: Source> Source for Merge<A, B> {
    type Item = Either<A::Item, B::Item>;

    async fn next(&mut self) -> Self::Item {
        // `select` polls its first argument first, so whoever won last goes second.
        let item = if self.b_first {
            match select(self.b.next(), self.a.next()).await {
                Either::First(b) => Either::Second(b),
                Either::Second(a) => Either::First(a),
            }
        } else {
            select(self.a.next(), self.b.next()).await
        };
        self.b_first = matches!(item, Either::First(_));
        item
    }
}
