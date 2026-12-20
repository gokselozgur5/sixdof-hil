const INERTIA: [[f64; 3]; 3] = [[4.0, 1.0, 0.5], [1.0, 3.0, 0.25], [0.5, 0.25, 5.0]];
const OMEGA: [f64; 3] = [0.2, -0.3, 0.4];
const IDENTITY: [f64; 4] = [1.0, 0.0, 0.0, 0.0];

fn rotate(quat: [f64; 4], [hx, hy, hz]: [f64; 3]) -> [f64; 3] {
    let [w, x, y, z] = quat;
    let [tx, ty, tz] = [
        2.0 * (y * hz - z * hy),
        2.0 * (z * hx - x * hz),
        2.0 * (x * hy - y * hx),
    ];
    [
        hx + w * tx + y * tz - z * ty,
        hy + w * ty + z * tx - x * tz,
        hz + w * tz + x * ty - y * tx,
    ]
}

fn inertia_mul(inertia: [[f64; 3]; 3], vector: [f64; 3]) -> [f64; 3] {
    inertia.map(|[a, b, c]| a * vector[0] + b * vector[1] + c * vector[2])
}

fn inertial_momentum(quat: [f64; 4], omega: [f64; 3], inertia: [[f64; 3]; 3]) -> [f64; 3] {
    rotate(quat, inertia_mul(inertia, omega))
}

#[test]
fn identity_attitude_keeps_body_momentum_in_ned() {
    let body = inertia_mul(INERTIA, OMEGA);
    assert_eq!(body, [0.7, -0.6, 2.025]);
    assert_eq!(inertial_momentum(IDENTITY, OMEGA, INERTIA), body);
}
