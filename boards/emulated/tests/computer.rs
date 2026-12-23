//! The computer's half of the comparison.

#[test]
fn a_computer_gets_the_same_numbers() {
    let found = [numbers::attitude(), numbers::kalman(), numbers::checks()];
    let known = [numbers::ATTITUDE, numbers::KALMAN, numbers::CHECKS];
    assert_eq!(found, known, "{found:#x?}");
}
