//! Reads descriptions of types, which come from the device and may be damaged or made up.

use postcard_schema::schema::owned::OwnedNamedType;

/// How deeply types may be nested. Each level takes stack here and in everything that looks at the
/// type later, and a frame has room for 18 000 of them.
const DEEPEST: usize = 64;

/// The description at the start of `from`, or `None` if it is damaged or nested too deeply.
pub(super) fn read(from: &[u8]) -> Option<OwnedNamedType> {
    skip_type(&mut &*from, DEEPEST)?;
    Some(postcard::take_from_bytes(from).ok()?.0)
}

fn number(from: &mut &[u8]) -> Option<u32> {
    let (number, rest) = postcard::take_from_bytes(from).ok()?;
    *from = rest;
    Some(number)
}

fn skip_text(from: &mut &[u8]) -> Option<()> {
    let length = usize::try_from(number(from)?).ok()?;
    *from = from.get(length..)?;
    Some(())
}

/// Goes over a list. Each item takes a byte or more, so a wrong count ends soon.
fn skip_all(from: &mut &[u8], mut skip: impl FnMut(&mut &[u8]) -> Option<()>) -> Option<()> {
    (0..number(from)?).try_for_each(|_| skip(from))
}

/// Goes over a type without building it, `left` levels deep at most.
///
/// The numbers are the positions in `OwnedDataModelType` and `OwnedDataModelVariant`, which are part
/// of the stream's format.
fn skip_type(from: &mut &[u8], left: usize) -> Option<()> {
    let left = left.checked_sub(1)?;
    let inner = |from: &mut &[u8]| skip_type(from, left);
    let field = |from: &mut &[u8]| {
        skip_text(from)?;
        skip_type(from, left)
    };
    skip_text(from)?;
    match number(from)? {
        // Numbers, text, bytes, nothing, and a type itself.
        0..=17 | 19 | 20 | 28 => Some(()),
        // `Option`, a struct with one unnamed field, and a sequence.
        18 | 21 | 22 => inner(from),
        // A tuple, and a struct with several unnamed fields.
        23 | 24 => skip_all(from, inner),
        // A map.
        25 => {
            inner(from)?;
            inner(from)
        }
        // A struct.
        26 => skip_all(from, field),
        // An enum, with its variants.
        27 => skip_all(from, |from| {
            skip_text(from)?;
            match number(from)? {
                0 => Some(()),
                1 => inner(from),
                2 => skip_all(from, inner),
                3 => skip_all(from, field),
                _ => None,
            }
        }),
        _ => None,
    }
}

#[cfg(test)]
mod tests {
    use std::{collections::BTreeMap, string::String, vec, vec::Vec};

    use postcard_schema::{Schema, schema::NamedType};

    use super::*;

    #[derive(Schema)]
    struct Unit;
    #[derive(Schema)]
    struct New(#[expect(dead_code, reason = "only described")] f32);
    #[derive(Schema)]
    struct Two(#[expect(dead_code, reason = "only described")] i8, Unit);
    #[derive(Schema)]
    #[expect(dead_code, reason = "only described")]
    enum Choice {
        A,
        B(New),
        C(u64, Two),
        D { x: Option<bool>, y: [char; 3] },
    }
    #[derive(Schema)]
    #[expect(dead_code, reason = "only described")]
    struct All {
        choice: Choice,
        list: Vec<Two>,
        map: BTreeMap<String, Choice>,
        nothing: (),
        small: (i16, i32, i64, i128, u16),
        large: (u32, u128, f64),
    }

    #[test]
    fn it_knows_all_kinds_of_types() {
        let kinds: [&NamedType; 5] = [
            All::SCHEMA,
            Choice::SCHEMA,
            OwnedNamedType::SCHEMA,
            <Vec<u8>>::SCHEMA,
            <Option<u8>>::SCHEMA,
        ];
        for schema in kinds {
            let bytes = postcard::to_extend(schema, vec![]).unwrap();
            let mut rest = &[&bytes[..], &[7; 3]].concat()[..];
            assert_eq!(read(rest), Some(schema.into()), "{schema:?}");
            // Exactly the type, and nothing after it.
            skip_type(&mut rest, 9).unwrap();
            assert_eq!(rest, [7; 3], "{schema:?}");
            for end in 0..bytes.len() {
                assert_eq!(read(&bytes[..end]), None);
            }
        }
    }

    #[test]
    fn wrong_counts_end_soon() {
        // A tuple with 4 billion elements, and nothing behind it.
        assert_eq!(read(&[0, 23, 0xFF, 0xFF, 0xFF, 0xFF, 0x0F]), None);
        assert_eq!(read(&[0]), None);
        // A kind that does not exist.
        assert_eq!(read(&[0, 29]), None);
    }
}
