/// Decode an unsigned degrees-and-decimal-minutes field, enforcing axis bounds.
pub(super) fn degrees(field: &str, degree_digits: usize, limit: u16) -> Option<f64> {
    let (whole, fraction) = match field.split_once('.') {
        Some((whole, fraction))
            if !fraction.is_empty() && fraction.bytes().all(|byte| byte.is_ascii_digit()) =>
        {
            (whole, Some(fraction))
        }
        Some(_) => return None,
        None => (field, None),
    };
    if whole.len() != degree_digits + 2 || !whole.bytes().all(|byte| byte.is_ascii_digit()) {
        return None;
    }

    let (degrees, minutes) = whole.split_at(degree_digits);
    let degrees: u16 = degrees.parse().ok()?;
    let minutes: u8 = minutes.parse().ok()?;
    if minutes >= 60
        || degrees > limit
        || (degrees == limit
            && (minutes != 0 || fraction.is_some_and(|digits| digits.bytes().any(|b| b != b'0'))))
    {
        return None;
    }

    let minutes: f64 = field[degree_digits..].parse().ok()?;
    Some(f64::from(degrees) + minutes / 60.0)
}
