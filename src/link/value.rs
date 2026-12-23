use std::{
    boxed::Box,
    string::{String, ToString},
    vec::Vec,
};

use postcard_schema::schema::owned::{OwnedDataModelType, OwnedDataModelVariant, OwnedNamedType};
use serde::de::DeserializeOwned;

/// A value of any type, taken apart with the help of its description.
///
/// This is how a program can show data from firmware that it has never seen.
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
    /// An array, a tuple, a list or raw bytes.
    List(Vec<Value>),
    /// A struct.
    Struct {
        /// The name of the type, such as `Uncertain`.
        name: String,
        /// Its fields in order.
        fields: Vec<(String, Value)>,
    },
    /// One of the choices of an enum.
    Choice {
        /// Which one.
        name: String,
        /// What it holds. [`Value::Empty`] if nothing.
        value: Box<Value>,
    },
}

/// More elements than any frame can hold.
const MOST: usize = 1 << 16;

fn take<T: DeserializeOwned>(from: &mut &[u8]) -> Option<T> {
    let (value, rest) = postcard::take_from_bytes(from).ok()?;
    *from = rest;
    Some(value)
}

impl Value {
    /// Reads a value in the `postcard` format. `None` if it does not match the description.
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
            Ty::ByteArray => {
                let bytes: Vec<u8> = take(from)?;
                Self::List(bytes.into_iter().map(|b| Self::Number(b.into())).collect())
            }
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
