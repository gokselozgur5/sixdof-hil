use sixdof_dynamics::SimError;
use sixdof_env::AirPropertiesError;
use sixdof_vehicles::{AirDataError, TableError, WingError, WingLoadError};
use std::error::Error;
use std::fmt::{Debug, Display};

fn assert_wraps<E, I>(error: E, inner: I) -> String
where
    E: Error + 'static,
    I: Error + Display + Debug + PartialEq + 'static,
{
    let debug = format!("{error:?}");
    let boxed: Box<dyn Error> = Box::new(error);
    let (message, cause) = (boxed.to_string(), inner.to_string());
    assert!(message.contains(&cause) && message != cause && message != debug);
    let source = boxed.source().and_then(|e| e.downcast_ref::<I>());
    assert_eq!(source, Some(&inner));
    message
}

#[test]
fn air_data_errors_wrap_their_cause() {
    let velocity = SimError::NonFiniteState;
    let atmosphere = AirPropertiesError::InvalidPressure;
    assert_wraps(AirDataError::Velocity(velocity), velocity);
    assert_wraps(AirDataError::Atmosphere(atmosphere), atmosphere);
    let overflow: Box<dyn Error> = Box::new(AirDataError::Overflow);
    assert!(!overflow.to_string().is_empty());
    assert_ne!(
        overflow.to_string(),
        format!("{:?}", AirDataError::Overflow)
    );
    assert!(overflow.source().is_none());
}

#[test]
fn wing_errors_are_distinct_and_wrap_their_cause() {
    let air = AirDataError::Overflow;
    let table = TableError::AngleOutOfRange;
    let load = WingLoadError::Overflow;
    let air_message = assert_wraps(WingError::AirData(air), air);
    let table_message = assert_wraps(WingError::Table(table), table);
    let load_message = assert_wraps(WingError::Load(load), load);
    assert_ne!(air_message, table_message);
    assert_ne!(air_message, load_message);
    assert_ne!(table_message, load_message);
}
