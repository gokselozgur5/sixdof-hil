use std::{collections::BTreeSet, error::Error, fmt, num::NonZeroU64};

use serde::de::{value::MapAccessDeserializer, MapAccess, Visitor};
use serde::{Deserialize, Deserializer};
use sixdof_dynamics::SimClock;

/// Canonical input to an offline simulation.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Scenario {
    pub seed: u64,
    pub clock: SimClock,
    pub sensors: Vec<SensorConfig>,
}

/// A fixed sensor schedule in simulation time.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct SensorConfig {
    pub id: String,
    pub period_ns: NonZeroU64,
}

/// Failure to decode or validate a scenario before simulation.
#[derive(Debug)]
pub enum ConfigError {
    Toml(toml::de::Error),
    Json(serde_json::Error),
    InvalidSeed,
    TimeOverflow,
    ZeroTimeStep,
    MissingSensors,
    EmptySensorId,
    DuplicateSensor(String),
    ZeroSensorPeriod(String),
}

impl fmt::Display for ConfigError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Toml(err) => write!(f, "invalid TOML scenario: {err}"),
            Self::Json(err) => write!(f, "invalid JSON scenario: {err}"),
            Self::InvalidSeed => f.write_str("seed must be an unsigned 64-bit decimal integer"),
            Self::TimeOverflow => f.write_str("time exceeds the nanosecond clock range"),
            Self::ZeroTimeStep => f.write_str("time step must be positive"),
            Self::MissingSensors => f.write_str("at least one sensor is required"),
            Self::EmptySensorId => {
                f.write_str("sensor identifier must contain a non-whitespace character")
            }
            Self::DuplicateSensor(id) => write!(f, "duplicate sensor identifier {id:?}"),
            Self::ZeroSensorPeriod(id) => write!(f, "period of sensor {id:?} must be positive"),
        }
    }
}

impl Error for ConfigError {
    fn source(&self) -> Option<&(dyn Error + 'static)> {
        match self {
            Self::Toml(err) => Some(err),
            Self::Json(err) => Some(err),
            _ => None,
        }
    }
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct ScenarioInput {
    seed: Seed,
    start_time: Record<TimeQuantity>,
    time_step: Record<TimeQuantity>,
    sensors: Vec<Record<SensorInput>>,
}

#[derive(Deserialize)]
#[serde(untagged)]
enum Seed {
    Integer(u64),
    Decimal(String),
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct SensorInput {
    id: String,
    period: Record<TimeQuantity>,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct TimeQuantity {
    value: u64,
    unit: TimeUnit,
}

#[derive(Deserialize)]
#[serde(rename_all = "lowercase")]
enum TimeUnit {
    Ns,
    Us,
    Ms,
    S,
}

impl TimeQuantity {
    fn nanoseconds(&self) -> Result<u64, ConfigError> {
        let scale = match self.unit {
            TimeUnit::Ns => 1,
            TimeUnit::Us => 1_000,
            TimeUnit::Ms => 1_000_000,
            TimeUnit::S => 1_000_000_000,
        };
        self.value
            .checked_mul(scale)
            .ok_or(ConfigError::TimeOverflow)
    }
}

impl ScenarioInput {
    fn clock(&self) -> Result<SimClock, ConfigError> {
        let clock = SimClock {
            tick: 0,
            time_ns: self.start_time.0.nanoseconds()?,
            dt_ns: self.time_step.0.nanoseconds()?,
        };
        if clock.dt_ns == 0 {
            return Err(ConfigError::ZeroTimeStep);
        }
        let mut next_clock = clock;
        next_clock
            .advance()
            .map_err(|_| ConfigError::TimeOverflow)?;
        Ok(clock)
    }
}

impl SensorInput {
    fn schedules(input: Vec<Record<Self>>) -> Result<Vec<SensorConfig>, ConfigError> {
        if input.is_empty() {
            return Err(ConfigError::MissingSensors);
        }
        let mut ids = BTreeSet::new();
        let mut sensors = Vec::with_capacity(input.len());
        for Record(sensor) in &input {
            if sensor.id.trim().is_empty() {
                return Err(ConfigError::EmptySensorId);
            }
            if !ids.insert(sensor.id.as_str()) {
                return Err(ConfigError::DuplicateSensor(sensor.id.clone()));
            }
        }
        for Record(sensor) in input {
            let period_ns = NonZeroU64::new(sensor.period.0.nanoseconds()?)
                .ok_or_else(|| ConfigError::ZeroSensorPeriod(sensor.id.clone()))?;
            sensors.push(SensorConfig {
                id: sensor.id,
                period_ns,
            });
        }
        Ok(sensors)
    }
}

impl Seed {
    fn value(&self) -> Result<u64, ConfigError> {
        match self {
            Self::Integer(value) => Ok(*value),
            Self::Decimal(value) if value.bytes().all(|byte| byte.is_ascii_digit()) => {
                value.parse().map_err(|_| ConfigError::InvalidSeed)
            }
            Self::Decimal(_) => Err(ConfigError::InvalidSeed),
        }
    }
}

impl TryFrom<ScenarioInput> for Scenario {
    type Error = ConfigError;

    fn try_from(input: ScenarioInput) -> Result<Self, Self::Error> {
        let seed = input.seed.value()?;
        let clock = input.clock()?;
        let sensors = SensorInput::schedules(input.sensors)?;
        Ok(Self {
            seed,
            clock,
            sensors,
        })
    }
}

impl Scenario {
    /// Returns a versioned identity for normalized values, preserving sensor order.
    ///
    /// The bytes depend only on scenario fields and can be compared directly.
    pub fn canonical_identity(&self) -> Vec<u8> {
        let mut identity = b"sixdof-scenario-v1".to_vec();
        for value in [
            self.seed,
            self.clock.tick,
            self.clock.time_ns,
            self.clock.dt_ns,
        ] {
            identity.extend_from_slice(&value.to_le_bytes());
        }
        for sensor in &self.sensors {
            let id = sensor.id.as_bytes();
            identity.extend_from_slice(&(id.len() as u64).to_le_bytes());
            identity.extend_from_slice(id);
            identity.extend_from_slice(&sensor.period_ns.get().to_le_bytes());
        }
        identity
    }

    /// Loads a TOML scenario. Use a decimal string for seeds above TOML's signed integer range.
    pub fn from_toml(input: &str) -> Result<Self, ConfigError> {
        toml::from_str::<ScenarioInput>(input)
            .map_err(ConfigError::Toml)?
            .try_into()
    }

    /// Loads a JSON scenario using the same schema as TOML.
    ///
    /// The required fields are `seed`, `start_time`, `time_step`, and `sensors`.
    /// Each sensor has an `id` and a `period`. Each time quantity has an integer
    /// `value` and a `unit` of `ns`, `us`, `ms`, or `s`.
    pub fn from_json(input: &str) -> Result<Self, ConfigError> {
        serde_json::from_str::<Record<ScenarioInput>>(input)
            .map_err(ConfigError::Json)?
            .0
            .try_into()
    }
}

// Struct deserialization can also accept positional sequences.
struct Record<T>(T);

impl<'de, T: Deserialize<'de>> Deserialize<'de> for Record<T> {
    fn deserialize<D: Deserializer<'de>>(deserializer: D) -> Result<Self, D::Error> {
        struct RecordVisitor<T>(std::marker::PhantomData<T>);

        impl<'de, T: Deserialize<'de>> Visitor<'de> for RecordVisitor<T> {
            type Value = Record<T>;

            fn expecting(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
                formatter.write_str("a record with named fields")
            }

            fn visit_map<A: MapAccess<'de>>(self, map: A) -> Result<Self::Value, A::Error> {
                T::deserialize(MapAccessDeserializer::new(map)).map(Record)
            }
        }

        deserializer.deserialize_map(RecordVisitor(std::marker::PhantomData))
    }
}
