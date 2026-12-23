//! Translates between text and values of any type, with the help of their description.

use std::fmt::Write as _;

use anyhow::{Context, bail, ensure};
use serde_json::Value as Json;
use surf::link::{Input, InputKind, Value};
use surf::postcard::to_allocvec;
use surf::postcard_schema::schema::owned::{
    OwnedDataModelType as Ty, OwnedDataModelVariant as Variant, OwnedNamedType, OwnedNamedValue,
};

/// Reads a value from text and writes it in the `postcard` format, to be sent to a device.
///
/// The text is JSON, such as `0.5`, `[1, 2]` or `{"Open": {"percent": 40}}`. Words that are
/// not JSON do not need quotes, and nothing at all stands for the empty value.
///
/// # Errors
///
/// If the text does not fit the type.
///
/// ```
/// use crabsurf_view::parse;
/// use surf::postcard_schema::Schema;
///
/// assert_eq!(parse(&<(u8, bool)>::SCHEMA.into(), "[7, true]").unwrap(), [7, 1]);
/// assert!(parse(&u8::SCHEMA.into(), "300").is_err());
/// ```
pub fn parse(schema: &OwnedNamedType, text: &str) -> anyhow::Result<Vec<u8>> {
    let text = text.trim();
    let json = match serde_json::from_str(text) {
        Ok(json) => json,
        Err(_) if text.is_empty() => Json::Null,
        // It was meant to be JSON, so say what is wrong with it.
        Err(error) if text.starts_with(['{', '[', '"']) => return Err(error.into()),
        Err(_) => Json::String(text.into()),
    };
    // `on` and `12` are fine as text.
    let json = match (&schema.ty, json) {
        (Ty::String, json) if !json.is_string() => Json::String(text.into()),
        (_, json) => json,
    };
    let mut bytes = vec![];
    write(schema, &json, &mut bytes)?;
    Ok(bytes)
}

fn number<T>(json: &Json, name: &str) -> anyhow::Result<T>
where
    T: TryFrom<i128>,
{
    let number = json.as_i64().map(i128::from);
    let number = number.or_else(|| json.as_u64().map(i128::from));
    let number = number.and_then(|n| T::try_from(n).ok());
    number.with_context(|| format!("{json} is not a {name}"))
}

fn write(schema: &OwnedNamedType, json: &Json, to: &mut Vec<u8>) -> anyhow::Result<()> {
    macro_rules! integer {
        ($type:ty) => {
            to_allocvec(&number::<$type>(json, stringify!($type))?)?
        };
    }
    let float = || {
        json.as_f64()
            .with_context(|| format!("{json} is not a number"))
    };
    let text = || json.as_str().with_context(|| format!("{json} is not text"));
    to.extend(match &schema.ty {
        Ty::Bool => {
            let on = json.as_bool();
            to_allocvec(&on.with_context(|| format!("{json} is not true or false"))?)?
        }
        Ty::I8 => integer!(i8),
        Ty::U8 => integer!(u8),
        Ty::I16 => integer!(i16),
        Ty::U16 => integer!(u16),
        Ty::I32 => integer!(i32),
        Ty::U32 => integer!(u32),
        Ty::I64 | Ty::Isize => integer!(i64),
        Ty::U64 | Ty::Usize => integer!(u64),
        Ty::F32 => {
            let number = float()? as f32;
            ensure!(number.is_finite(), "{json} is too large for an f32");
            to_allocvec(&number)?
        }
        Ty::F64 => to_allocvec(&float()?)?,
        Ty::String => to_allocvec(text()?)?,
        Ty::Char => {
            let mut chars = text()?.chars();
            let (Some(char), None) = (chars.next(), chars.next()) else {
                bail!("{json} is not a single character");
            };
            to_allocvec(&char)?
        }
        Ty::Unit | Ty::UnitStruct => {
            ensure!(json.is_null(), "nothing is expected here, not {json}");
            vec![]
        }
        Ty::Option(_) if json.is_null() => vec![0],
        Ty::Option(some) => {
            to.push(1);
            return write(some, json, to);
        }
        Ty::NewtypeStruct(inner) => return write(inner, json, to),
        Ty::Seq(item) => {
            let items = json
                .as_array()
                .with_context(|| format!("{json} is not a list"))?;
            to.extend(to_allocvec(&(items.len() as u64))?);
            return items.iter().try_for_each(|json| write(item, json, to));
        }
        Ty::Tuple(types) | Ty::TupleStruct(types) => return list(types, json, to),
        Ty::Struct(_) if matches!(&*schema.name, "Batch" | "Block" | "Scan" | "Cloud") => {
            bail!("a {} cannot be written as text", schema.name)
        }
        Ty::Struct(fields) => return write_fields(fields, json, to),
        Ty::Enum(choices) => {
            let (name, value) = match json {
                Json::String(name) => (name, &Json::Null),
                Json::Object(one) if one.len() == 1 => one.iter().next().context("there is one")?,
                _ => bail!("{json} is not one of the choices of {}", schema.name),
            };
            let Some(i) = choices.iter().position(|choice| choice.name == *name) else {
                let names: Vec<_> = choices.iter().map(|choice| &*choice.name).collect();
                bail!("{name} is not one of {}", names.join(", "));
            };
            to.extend(to_allocvec(&u32::try_from(i)?)?);
            return match &choices[i].ty {
                Variant::UnitVariant => {
                    ensure!(value.is_null(), "{name} has no value");
                    Ok(())
                }
                Variant::NewtypeVariant(inner) => write(inner, value, to),
                Variant::TupleVariant(types) => list(types, value, to),
                Variant::StructVariant(fields) => write_fields(fields, value, to),
            }
            .with_context(|| format!("in {name}"));
        }
        _ => bail!("a {} cannot be written as text", schema.name),
    });
    Ok(())
}

fn list(types: &[OwnedNamedType], json: &Json, to: &mut Vec<u8>) -> anyhow::Result<()> {
    let items = json.as_array().filter(|items| items.len() == types.len());
    let items = items.with_context(|| format!("{json} is not a list of {}", types.len()))?;
    let mut both = types.iter().zip(items);
    both.try_for_each(|(schema, json)| write(schema, json, to))
}

fn write_fields(fields: &[OwnedNamedValue], json: &Json, to: &mut Vec<u8>) -> anyhow::Result<()> {
    let names: Vec<_> = fields.iter().map(|field| &*field.name).collect();
    let object = json.as_object();
    let object = object.with_context(|| format!("{json} has no {}", names.join(", ")))?;
    if let Some(name) = object.keys().find(|name| !names.contains(&&***name)) {
        bail!("there is no {name}, only {}", names.join(", "));
    }
    for field in fields {
        let json = object.get(&field.name);
        let json = json.with_context(|| format!("{} is missing", field.name))?;
        write(&field.ty, json, to).with_context(|| format!("in {}", field.name))?;
    }
    Ok(())
}

/// Writes a value in a form for people.
#[must_use]
pub fn describe(value: &Value) -> String {
    let list = |items: &[Value]| items.iter().map(describe).collect::<Vec<_>>().join(", ");
    match value {
        Value::Number(n) => n.to_string(),
        Value::Bool(on) => on.to_string(),
        Value::Text(text) => format!("{text:?}"),
        Value::Empty => String::new(),
        Value::List(items) => format!("[{}]", list(items)),
        Value::Bytes(bytes) => format!("{bytes:?}"),
        Value::Struct { name, fields } => {
            let mut text = format!("{name} {{ ");
            for (i, (field, value)) in fields.iter().enumerate() {
                let comma = if i > 0 { ", " } else { "" };
                let _ = write!(text, "{comma}{field}: {}", describe(value));
            }
            text + " }"
        }
        Value::Choice { name, value } => match describe(value) {
            value if value.is_empty() => name.clone(),
            value => format!("{name}({value})"),
        },
    }
}

/// Says what an input takes, on one line.
#[must_use]
pub fn describe_input(input: &Input) -> String {
    let kind = match input.kind {
        InputKind::Setting => "setting",
        InputKind::Command => "command",
    };
    let mut text = format!("{} ({kind}): {}", input.name, input.schema);
    if !matches!(input.answer.ty, Ty::Unit) {
        let _ = write!(text, " -> {}", input.answer);
    }
    text
}
