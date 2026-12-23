//! Text becomes values and back.

use std::collections::BTreeSet;

use crabsurf_view::{describe, parse};
use surf::link::Value;
use surf::postcard::to_allocvec;
use surf::postcard_schema::Schema;
use surf::serde::{Serialize, de::DeserializeOwned};

#[derive(Debug, PartialEq, serde::Serialize, serde::Deserialize, Schema)]
enum Valve {
    Close,
    Open { percent: u8, slowly: Option<bool> },
    Wait(f32),
    Move(i16, i16),
}

#[derive(Debug, PartialEq, serde::Serialize, serde::Deserialize, Schema)]
struct Plan {
    name: String,
    steps: Vec<Valve>,
}

/// Has to become this value, and nothing else.
fn check<T>(text: &str, value: &T, described: &str)
where
    T: Serialize + DeserializeOwned + Schema + PartialEq + std::fmt::Debug,
{
    let bytes = parse(&T::SCHEMA.into(), text).unwrap_or_else(|e| panic!("{text}: {e:#}"));
    assert_eq!(bytes, to_allocvec(value).unwrap(), "{text}");
    let read = Value::read(&T::SCHEMA.into(), &bytes).unwrap();
    assert_eq!(describe(&read), described);
}

fn error<T: Schema>(text: &str) -> String {
    let result = parse(&T::SCHEMA.into(), text);
    format!("{:#}", result.expect_err(text))
}

#[test]
fn text_becomes_values() {
    check("0.5", &0.5_f32, "0.5");
    check("3", &3.0_f64, "3");
    check("-129", &-129_i16, "-129");
    check("18446744073709551615", &u64::MAX, "18446744073709552000");
    check("-9223372036854775808", &i64::MIN, "-9223372036854776000");
    check("true", &true, "true");
    check("", &(), "");
    check("  7 ", &7_u8, "7");
    check("null", &None::<u8>, "");
    check("7", &Some(7_u8), "7");
    check(
        "[1, [2, false]]",
        &(1_u8, (2_u16, false)),
        "[1, [2, false]]",
    );
    // Text needs no quotes, whatever it looks like.
    check("hello world", &"hello world".to_owned(), "\"hello world\"");
    check("12", &"12".to_owned(), "\"12\"");
    check("\"12\"", &"12".to_owned(), "\"12\"");
    check("x", &'x', "\"x\"");

    check("Close", &Valve::Close, "Close");
    let open = Valve::Open {
        percent: 40,
        slowly: None,
    };
    let text = r#"{"Open": {"slowly": null, "percent": 40}}"#;
    check(text, &open, "Open(Open { percent: 40, slowly:  })");
    check(r#"{"Wait": 1.5}"#, &Valve::Wait(1.5), "Wait(1.5)");
    check(r#"{"Move": [1, -2]}"#, &Valve::Move(1, -2), "Move([1, -2])");
    let plan = Plan {
        name: "wash".into(),
        steps: vec![Valve::Wait(2.0), Valve::Close],
    };
    let text = r#"{"name": "wash", "steps": [{"Wait": 2}, "Close"]}"#;
    check(
        text,
        &plan,
        "Plan { name: \"wash\", steps: [Wait(2), Close] }",
    );
}

#[test]
fn mistakes_are_explained() {
    let errors = [
        error::<u8>("256"),
        error::<u8>("-1"),
        error::<u8>("1.5"),
        error::<f32>("1e99"),
        error::<bool>("1"),
        error::<()>("1"),
        error::<char>("xy"),
        error::<(u8, u8)>("[1]"),
        error::<Valve>("Opne"),
        error::<Valve>("Open"),
        error::<Valve>(r#"{"Close": 1}"#),
        error::<Valve>(r#"{"Open": {"percent": 1}}"#),
        error::<Valve>(r#"{"Open": {"percent": 1, "slowly": null, "x": 1}}"#),
        error::<Valve>(r#"{"Open": {"percent": 300, "slowly": null}}"#),
        error::<Valve>(r#"{"Open": {"#),
    ];
    // Each one says something else, so nobody has to guess.
    assert_eq!(errors.iter().collect::<BTreeSet<_>>().len(), errors.len());
    assert_eq!(errors[0], "256 is not a u8");
    assert_eq!(errors[8], "Opne is not one of Close, Open, Wait, Move");
    assert_eq!(errors[11], "in Open: slowly is missing");
    assert_eq!(errors[12], "in Open: there is no x, only percent, slowly");
    assert_eq!(errors[13], "in Open: in percent: 300 is not a u8");
}
