#![expect(
    clippy::cast_possible_truncation,
    clippy::cast_possible_wrap,
    clippy::cast_sign_loss,
    reason = "this reads packed bits, whose width was checked"
)]

use std::{
    boxed::Box,
    string::{String, ToString},
    vec::Vec,
};

use postcard_schema::schema::owned::{
    OwnedDataModelType, OwnedDataModelVariant, OwnedNamedType, OwnedNamedValue,
};
use serde::de::DeserializeOwned;

/// A value of any type, taken apart with the help of its description.
///
/// This is how a program can show data from firmware that it has never seen.
///
/// The types in [`pack`](crate::pack) come out unpacked and in their real unit: a `Batch` as a
/// struct with the lists `after`, in clock ticks since the reading before, and `rows`. The first of
/// `after` means nothing. A
/// `Block` as a struct with the list `numbers`. A `Scan` has `turn`, `duration` in ticks and
/// `points` with distance and angle, and a `Cloud` has `turn` and `points` with coordinates.
#[derive(Clone, Debug, PartialEq)]
pub enum Value {
    /// Any kind of number. Integers beyond 2⁵³ are rounded.
    Number(f64),
    /// True or false.
    Bool(bool),
    /// Text, or a single character.
    Text(String),
    /// Nothing, such as `None` or `()`.
    Empty,
    /// An array, a tuple or a list.
    List(Vec<Self>),
    /// Raw bytes.
    Bytes(Vec<u8>),
    /// A struct.
    Struct {
        /// The name of the type, such as `Uncertain`.
        name: String,
        /// Its fields in order.
        fields: Vec<(String, Self)>,
    },
    /// One of the choices of an enum.
    Choice {
        /// Which one.
        name: String,
        /// What it holds. [`Value::Empty`] if nothing.
        value: Box<Self>,
    },
}

/// More elements than any frame can hold.
const MOST: usize = 1 << 16;

fn take<T: DeserializeOwned>(from: &mut &[u8]) -> Option<T> {
    let (value, rest) = postcard::take_from_bytes(from).ok()?;
    *from = rest;
    Some(value)
}

fn take_bytes<'a>(from: &mut &'a [u8]) -> Option<&'a [u8]> {
    let size = usize::try_from(take::<u64>(from)?).ok()?;
    let (bytes, rest) = from.split_at_checked(size)?;
    *from = rest;
    Some(bytes)
}

/// How the types in [`pack`](crate::pack) call bytes that are really numbers.
const PACKED: &str = "packed ";

/// Bytes per number of a packed type.
fn width(name: &str) -> Option<usize> {
    match name.strip_prefix(PACKED)? {
        "i8" | "u8" => Some(1),
        "i16" | "u16" => Some(2),
        "i32" | "u32" => Some(4),
        _ => None,
    }
}

fn unpack(name: &str, bytes: &[u8]) -> Option<Vec<f64>> {
    let width = width(name)?;
    let signed = name.contains(" i");
    let unused = 32 - 8 * width as u32;
    let number = |bytes: &[u8]| {
        let raw = bytes.iter().rev().fold(0, |n, b| n << 8 | u32::from(*b));
        if signed {
            f64::from((raw << unused) as i32 >> unused)
        } else {
            f64::from(raw)
        }
    };
    bytes
        .len()
        .is_multiple_of(width)
        .then(|| bytes.chunks(width).map(number).collect())
}

impl Value {
    /// Reads a value in the `postcard` format. `None` if it does not match the description.
    #[must_use]
    pub fn read(schema: &OwnedNamedType, mut data: &[u8]) -> Option<Self> {
        let value = Self::take(schema, &mut data)?;
        data.is_empty().then_some(value)
    }

    fn list(types: &[OwnedNamedType], from: &mut &[u8]) -> Option<Self> {
        let items = types.iter().map(|schema| Self::take(schema, from));
        items.collect::<Option<_>>().map(Self::List)
    }

    fn fields<'a>(
        name: &str,
        fields: impl Iterator<Item = (&'a String, &'a OwnedNamedType)>,
        from: &mut &[u8],
    ) -> Option<Self> {
        let fields = fields.map(|(name, ty)| Some((name.clone(), Self::take(ty, from)?)));
        Some(Self::Struct {
            name: name.to_string(),
            fields: fields.collect::<Option<_>>()?,
        })
    }

    /// Undoes the layout of [`Batch`](crate::pack::Batch).
    fn batch(fields: &[OwnedNamedValue], from: &mut &[u8]) -> Option<Self> {
        let [_scale, _columns, rows] = fields else {
            return None;
        };
        let scale: f32 = take(from)?;
        let columns = usize::from(take::<u8>(from)?);
        let width = width(&rows.ty.name)?;
        let row = 4 + columns * width;
        let bytes = take_bytes(from)?;
        if columns == 0 || !bytes.len().is_multiple_of(row) {
            return None;
        }
        let (mut after, mut values) = (Vec::new(), Vec::new());
        for row in bytes.chunks(row) {
            let (time, numbers) = row.split_first_chunk()?;
            after.push(Self::Number(u32::from_le_bytes(*time).into()));
            let numbers = unpack(&rows.ty.name, numbers)?.into_iter();
            let numbers = numbers.map(|n| Self::Number(n * f64::from(scale)));
            values.push(Self::List(numbers.collect()));
        }
        Some(Self::Struct {
            name: "Batch".into(),
            fields: Vec::from([
                ("after".into(), Self::List(after)),
                ("rows".into(), Self::List(values)),
            ]),
        })
    }

    /// Undoes the layout of [`Block`](crate::pack::Block).
    fn block(fields: &[OwnedNamedValue], from: &mut &[u8]) -> Option<Self> {
        let [_scale, numbers] = fields else {
            return None;
        };
        let scale: f32 = take(from)?;
        let numbers = unpack(&numbers.ty.name, take_bytes(from)?)?.into_iter();
        let numbers = numbers.map(|n| Self::Number(n * f64::from(scale)));
        Some(Self::Struct {
            name: "Block".into(),
            fields: Vec::from([("numbers".into(), Self::List(numbers.collect()))]),
        })
    }

    /// Undoes the layout of a scan in `lidar`.
    fn scan(fields: &[OwnedNamedValue], from: &mut &[u8]) -> Option<Self> {
        let [_scale, _turn, _duration, points] = fields else {
            return None;
        };
        let scale: f32 = take(from)?;
        let turn: u32 = take(from)?;
        let duration: u32 = take(from)?;
        let numbers = unpack(&points.ty.name, take_bytes(from)?)?;
        let mut angle = 0_u16;
        let point = |point: &[f64]| {
            let [range, turned] = *point else { return None };
            angle = angle.wrapping_add(turned as u16);
            let radians = f64::from(angle as i16) / 65_536.0 * core::f64::consts::TAU;
            let range = range * f64::from(scale);
            Some(Self::List([range, radians].map(Self::Number).to_vec()))
        };
        let points = numbers.chunks(2).map(point).collect::<Option<_>>()?;
        Some(Self::Struct {
            name: "Scan".into(),
            fields: Vec::from([
                ("turn".into(), Self::Number(turn.into())),
                ("duration".into(), Self::Number(duration.into())),
                ("points".into(), Self::List(points)),
            ]),
        })
    }

    /// Undoes the layout of a cloud in `lidar`.
    fn cloud(fields: &[OwnedNamedValue], from: &mut &[u8]) -> Option<Self> {
        let [_scale, _turn, _columns, points] = fields else {
            return None;
        };
        let scale: f32 = take(from)?;
        let turn: u32 = take(from)?;
        let columns = usize::from(take::<u8>(from)?);
        let numbers = unpack(&points.ty.name, take_bytes(from)?)?;
        if columns < 3 || !numbers.len().is_multiple_of(columns) {
            return None;
        }
        // Brightness has no unit.
        let scaled = |(i, n): (usize, &f64)| if i < 3 { n * f64::from(scale) } else { *n };
        let point = |point: &[f64]| {
            let numbers = point.iter().enumerate().map(scaled);
            Self::List(numbers.map(Self::Number).collect())
        };
        Some(Self::Struct {
            name: "Cloud".into(),
            fields: Vec::from([
                ("turn".into(), Self::Number(turn.into())),
                (
                    "points".into(),
                    Self::List(numbers.chunks(columns).map(point).collect()),
                ),
            ]),
        })
    }

    fn take(schema: &OwnedNamedType, from: &mut &[u8]) -> Option<Self> {
        use OwnedDataModelType as Ty;

        Some(match &schema.ty {
            Ty::Bool => Self::Bool(take(from)?),
            Ty::I8 => Self::Number(take::<i8>(from)?.into()),
            Ty::U8 => Self::Number(take::<u8>(from)?.into()),
            Ty::I16 => Self::Number(take::<i16>(from)?.into()),
            Ty::I32 => Self::Number(take::<i32>(from)?.into()),
            Ty::I64 | Ty::Isize => Self::Number(take::<i64>(from)? as f64),
            Ty::I128 => Self::Number(take::<i128>(from)? as f64),
            Ty::U16 => Self::Number(take::<u16>(from)?.into()),
            Ty::U32 => Self::Number(take::<u32>(from)?.into()),
            Ty::U64 | Ty::Usize => Self::Number(take::<u64>(from)? as f64),
            Ty::U128 => Self::Number(take::<u128>(from)? as f64),
            Ty::F32 => Self::Number(take::<f32>(from)?.into()),
            Ty::F64 => Self::Number(take(from)?),
            Ty::Char => Self::Text(take::<char>(from)?.to_string()),
            Ty::String => Self::Text(take(from)?),
            Ty::ByteArray if schema.name.starts_with(PACKED) => {
                let numbers = unpack(&schema.name, take_bytes(from)?)?;
                Self::List(numbers.into_iter().map(Self::Number).collect())
            }
            Ty::ByteArray => Self::Bytes(take_bytes(from)?.to_vec()),
            Ty::Option(some) => match take::<u8>(from)? {
                0 => Self::Empty,
                1 => Self::take(some, from)?,
                _ => return None,
            },
            Ty::Unit | Ty::UnitStruct => Self::Empty,
            Ty::NewtypeStruct(inner) => Self::take(inner, from)?,
            Ty::Seq(item) => {
                let count = take::<u64>(from)?;
                let count = usize::try_from(count).ok().filter(|n| *n <= MOST)?;
                let items = (0..count).map(|_| Self::take(item, from));
                Self::List(items.collect::<Option<_>>()?)
            }
            Ty::Tuple(types) | Ty::TupleStruct(types) => Self::list(types, from)?,
            Ty::Struct(fields) if schema.name == "Batch" => Self::batch(fields, from)?,
            Ty::Struct(fields) if schema.name == "Block" => Self::block(fields, from)?,
            Ty::Struct(fields) if schema.name == "Scan" => Self::scan(fields, from)?,
            Ty::Struct(fields) if schema.name == "Cloud" => Self::cloud(fields, from)?,
            Ty::Struct(fields) => {
                let fields = fields.iter().map(|field| (&field.name, &field.ty));
                Self::fields(&schema.name, fields, from)?
            }
            Ty::Enum(choices) => {
                let choice = choices.get(usize::try_from(take::<u32>(from)?).ok()?)?;
                let value = match &choice.ty {
                    OwnedDataModelVariant::UnitVariant => Self::Empty,
                    OwnedDataModelVariant::NewtypeVariant(inner) => Self::take(inner, from)?,
                    OwnedDataModelVariant::TupleVariant(types) => Self::list(types, from)?,
                    OwnedDataModelVariant::StructVariant(fields) => {
                        let fields = fields.iter().map(|field| (&field.name, &field.ty));
                        Self::fields(&choice.name, fields, from)?
                    }
                };
                Self::Choice {
                    name: choice.name.clone(),
                    value: Box::new(value),
                }
            }
            // Nobody streams these.
            Ty::Map { .. } | Ty::Schema => return None,
        })
    }
}
