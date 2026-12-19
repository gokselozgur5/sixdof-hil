use sixdof_dynamics::{MassProperties, SimError};

const TENSOR: [[f64; 3]; 3] = [[4.0, 1.0, 0.0], [1.0, 3.0, 0.0], [0.0, 0.0, 5.0]];

#[test]
fn multiplies_and_solves_coupled_inertia() {
    let properties = MassProperties::new(2.0, TENSOR).unwrap();
    let vector = [1.0, 2.0, -1.0];
    let product = [6.0, 7.0, -5.0];

    assert_eq!(properties.mass(), 2.0);
    assert_eq!(properties.inertia_mul(vector), Ok(product));
    for (actual, expected) in properties
        .inertia_solve(product)
        .unwrap()
        .into_iter()
        .zip(vector)
    {
        assert!((actual - expected).abs() <= 1e-12);
    }
}

#[test]
fn solves_scaled_positive_definite_inertia() {
    for scale in [f64::from_bits(1), 2.0_f64.powi(1020)] {
        let tensor = TENSOR.map(|row| row.map(|entry| entry * scale));
        let properties = MassProperties::new(1.0, tensor).unwrap();
        let rhs = [6.0, 7.0, -5.0].map(|entry| entry * scale);
        let solution = properties.inertia_solve(rhs).unwrap();
        for (actual, expected) in solution.into_iter().zip([1.0, 2.0, -1.0]) {
            assert!((actual - expected).abs() <= 1e-12);
        }
    }
}

#[test]
fn rejects_invalid_mass_and_inertia() {
    let invalid = Err(SimError::NonPositiveMassOrInertia);
    assert_eq!(MassProperties::new(0.0, TENSOR), invalid);
    let nonsymmetric = [[4.0, 0.0, 0.0], [1.0, 3.0, 0.0], [0.0, 0.0, 5.0]];
    // The second pivot can round positive even though the first two rows coincide.
    let singular = [[2.0, 2.0, 0.0], [2.0, 2.0, 0.0], [0.0, 0.0, 5.0]];
    let indefinite = [[1.0, 2.0, 0.0], [2.0, 1.0, 0.0], [0.0, 0.0, 5.0]];
    for tensor in [nonsymmetric, singular, indefinite] {
        assert_eq!(MassProperties::new(1.0, tensor), invalid);
    }
}

#[test]
fn rejects_singular_inertia_with_rounded_positive_third_pivot() {
    // The dyadic vector [-1, 1, -1/32] lies in the exact null space:
    // the second row gives 1/1024 - (1/32)^2, and the other rows cancel.
    let singular = [
        [2.0, 2.0, 0.0],
        [2.0, 2.0 + 1.0 / 1024.0, 1.0 / 32.0],
        [0.0, 1.0 / 32.0, 1.0],
    ];
    assert_eq!(
        MassProperties::new(1.0, singular),
        Err(SimError::NonPositiveMassOrInertia)
    );
}

#[test]
fn rejects_nonfinite_parameters_and_vectors() {
    let mut infinite = TENSOR;
    infinite[0][1] = f64::INFINITY;
    let error = SimError::NonFiniteState;
    assert_eq!(MassProperties::new(f64::INFINITY, TENSOR), Err(error));
    assert_eq!(MassProperties::new(1.0, infinite), Err(error));

    let properties = MassProperties::new(1.0, TENSOR).unwrap();
    assert_eq!(properties.inertia_mul([f64::MAX, 0.0, 0.0]), Err(error));
    assert_eq!(properties.inertia_solve([0.0, f64::NAN, 0.0]), Err(error));
}
