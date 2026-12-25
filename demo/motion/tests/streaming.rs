//! What a viewer sees of the readings and the results.

use motion::{
    attitude::Attitude,
    imu::{Calibrated, Calibration, Failure, Imu, Poses, Progress},
};
use skeg::kalman::Verdict;
use surf::{
    link::Value,
    nalgebra::{Matrix3, Matrix6, UnitQuaternion, Vector3},
    postcard,
    postcard_schema::Schema,
    serde::Serialize,
};

const fn number(n: f64) -> Value {
    Value::Number(n)
}

fn choice(name: &str, value: Value) -> Value {
    Value::Choice {
        name: name.into(),
        value: Box::new(value),
    }
}

fn fields(name: &str, fields: &[(&str, Value)]) -> Value {
    let fields = fields
        .iter()
        .map(|(n, v)| ((*n).into(), v.clone()))
        .collect();
    Value::Struct {
        name: name.into(),
        fields,
    }
}

/// What someone without the type makes of the bytes.
fn through<T: Serialize + Schema>(value: T) -> Value {
    let bytes = postcard::to_allocvec(&value).unwrap();
    Value::read(&T::SCHEMA.into(), &bytes).unwrap()
}

#[test]
fn motion_and_attitude_can_be_streamed() {
    let numbers = |list: &[f64]| Value::List(list.iter().map(|n| number(*n)).collect());
    let imu = Imu {
        gyro: Vector3::new(1.0_f32, 2.0, 3.0),
        accel: Vector3::new(4.0, 5.0, 6.0),
    };
    let expected = fields(
        "Imu",
        &[
            ("gyro", numbers(&[1.0, 2.0, 3.0])),
            ("accel", numbers(&[4.0, 5.0, 6.0])),
        ],
    );
    assert_eq!(through(imu), expected);

    // Column by column.
    let covariance = Matrix6::from_fn(|row, column| (row + 10 * column) as f32);
    let columns = (0..6).map(|column| {
        let rows: Vec<_> = (0..6).map(|row| f64::from(row + 10 * column)).collect();
        numbers(&rows)
    });
    // Half a turn about y.
    let turned = UnitQuaternion::from_scaled_axis(Vector3::y() * std::f32::consts::PI);
    let half = f64::from(turned.w);
    let attitude = Attitude {
        orientation: turned.into(),
        rate: Vector3::new(5.0, 6.0, 7.0),
        bias: Vector3::new(8.0, 9.0, 10.0),
        covariance,
        verdict: Verdict {
            sensor: 0,
            accepted: true,
            surprise: 1.5,
            lean: 0.5,
            values: 2,
        },
    };
    let expected = fields(
        "Attitude",
        &[
            (
                "orientation",
                fields(
                    "Rotation",
                    &[("v", numbers(&[0.0, 1.0, 0.0])), ("w", number(half))],
                ),
            ),
            ("rate", numbers(&[5.0, 6.0, 7.0])),
            ("bias", numbers(&[8.0, 9.0, 10.0])),
            ("covariance", Value::List(columns.collect())),
            (
                "verdict",
                fields(
                    "Verdict",
                    &[
                        ("sensor", number(0.0)),
                        ("accepted", Value::Bool(true)),
                        ("surprise", number(1.5)),
                        ("lean", number(0.5)),
                        ("values", number(2.0)),
                    ],
                ),
            ),
        ],
    );
    assert_eq!(through(attitude), expected);
}

#[test]
fn a_calibration_can_be_streamed() {
    let numbers = |list: &[f64]| Value::List(list.iter().map(|n| number(*n)).collect());
    let calibration = |factor: f32| Calibration {
        gyro_offset: Vector3::new(1.0, 2.0, 3.0) * factor,
        accel_offset: Vector3::new(4.0, 5.0, 6.0) * factor,
        accel_matrix: Matrix3::new(1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 7.0, 8.0, 9.0) * factor,
    };
    // The matrix comes column by column.
    let expected = |factor: f64| {
        let scaled = |list: [f64; 3]| numbers(&list.map(|n| n * factor));
        let columns = [[1.0, 4.0, 7.0], [2.0, 5.0, 8.0], [3.0, 6.0, 9.0]];
        fields(
            "Calibration",
            &[
                ("gyro_offset", scaled([1.0, 2.0, 3.0])),
                ("accel_offset", scaled([4.0, 5.0, 6.0])),
                ("accel_matrix", Value::List(columns.map(scaled).to_vec())),
            ],
        )
    };
    assert_eq!(through(calibration(1.0)), expected(1.0));
    let done = Progress::Done(Calibrated {
        calibration: calibration(1.0),
        sigma: calibration(0.5),
    });
    let content = fields(
        "Calibrated",
        &[("calibration", expected(1.0)), ("sigma", expected(0.5))],
    );
    assert_eq!(through(done), choice("Done", content));

    let failed = Progress::<f32>::Failed(Failure::Turning);
    assert_eq!(
        through(failed),
        choice("Failed", choice("Turning", Value::Empty))
    );
    let poses = Poses {
        sides: [true, false, false, false, false, true],
        taken: 2,
        wanted: 6,
    };
    let sides = poses.sides.map(Value::Bool).to_vec();
    let content = fields(
        "Poses",
        &[
            ("sides", Value::List(sides)),
            ("taken", number(2.0)),
            ("wanted", number(6.0)),
        ],
    );
    let waiting = Progress::<f32>::Waiting(poses);
    assert_eq!(through(waiting), choice("Waiting", content));
}
