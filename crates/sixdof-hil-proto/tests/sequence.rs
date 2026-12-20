use sixdof_hil_proto::{
    ack::Ack,
    lockstep::{Lockstep, LockstepError},
};

const PENULTIMATE_TICK: u64 = u64::MAX - 1;
const FINAL_TICK: u64 = u64::MAX;
const LAST_COMMAND: u64 = 41;

#[test]
fn last_legal_response_advances_from_the_penultimate_tick() {
    let mut exchange = Lockstep::new(PENULTIMATE_TICK);
    exchange.queue(LAST_COMMAND).unwrap();

    assert_eq!(
        exchange.acknowledge(Ack {
            tick: PENULTIMATE_TICK
        }),
        Ok(Some(LAST_COMMAND))
    );
    assert_eq!(exchange.tick(), FINAL_TICK);
    assert_eq!(exchange.pending(), None);
}

#[test]
fn wraparound_and_tick_zero_do_not_acknowledge_the_final_tick() {
    let mut exchange = Lockstep::new(FINAL_TICK);
    exchange.queue(LAST_COMMAND).unwrap();

    assert_eq!(
        exchange.acknowledge(Ack { tick: FINAL_TICK }),
        Err(LockstepError::TickOverflow)
    );
    assert_eq!(exchange.tick(), FINAL_TICK);
    assert_eq!(exchange.pending(), Some(&LAST_COMMAND));

    assert_eq!(exchange.acknowledge(Ack { tick: 0 }), Ok(None));
    assert_eq!(exchange.tick(), FINAL_TICK);
    assert_eq!(exchange.pending(), Some(&LAST_COMMAND));
}
