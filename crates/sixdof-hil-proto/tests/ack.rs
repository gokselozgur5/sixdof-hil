use sixdof_hil_proto::{
    ack::Ack,
    lockstep::{Lockstep, LockstepError},
};

struct MockPeer {
    tick: u64,
}

impl MockPeer {
    fn receive(&mut self, tick: u64, command: u64) -> Ack {
        assert_eq!(tick, self.tick);
        assert_eq!(command, tick * 2);
        self.tick += 1;
        Ack { tick }
    }
}

#[test]
fn consecutive_commands_advance_once_per_matching_reply() {
    let mut exchange = Lockstep::new(0);
    let mut peer = MockPeer { tick: 0 };
    for tick in 0..3 {
        assert_eq!(exchange.tick(), tick);
        exchange.queue(tick * 2).unwrap();
        let reply = peer.receive(exchange.tick(), *exchange.pending().unwrap());
        assert_eq!(exchange.acknowledge(reply), Ok(Some(tick * 2)));
        assert_eq!(exchange.acknowledge(reply), Ok(None));
        assert_eq!(exchange.tick(), tick + 1);
        assert_eq!(exchange.pending(), None);
    }
}

#[test]
fn stale_and_future_replies_preserve_the_pending_command() {
    let mut exchange = Lockstep::new(5);
    exchange.queue(12).unwrap();
    assert_eq!(exchange.acknowledge(Ack { tick: 4 }), Ok(None));
    assert_eq!(
        exchange.acknowledge(Ack { tick: 6 }),
        Err(LockstepError::FutureAck {
            expected: 5,
            received: 6,
        })
    );
    assert_eq!(exchange.tick(), 5);
    assert_eq!(exchange.pending(), Some(&12));
    assert_eq!(exchange.acknowledge(Ack { tick: 5 }), Ok(Some(12)));
}

#[test]
fn matching_reply_requires_a_pending_command() {
    let mut exchange = Lockstep::<u8>::new(0);
    assert_eq!(
        exchange.acknowledge(Ack { tick: 0 }),
        Err(LockstepError::NoPendingCommand)
    );
    assert_eq!(exchange.tick(), 0);
    assert_eq!(exchange.pending(), None);
}

#[test]
fn a_second_command_cannot_replace_the_pending_command() {
    let mut exchange = Lockstep::new(0);
    exchange.queue(1).unwrap();
    assert_eq!(exchange.queue(2), Err(LockstepError::CommandPending));
    assert_eq!(exchange.tick(), 0);
    assert_eq!(exchange.pending(), Some(&1));
    assert_eq!(exchange.acknowledge(Ack { tick: 0 }), Ok(Some(1)));
}

#[test]
fn tick_overflow_preserves_the_pending_command() {
    let mut exchange = Lockstep::new(u64::MAX - 1);
    exchange.queue(12).unwrap();
    assert_eq!(
        exchange.acknowledge(Ack { tick: u64::MAX - 1 }),
        Ok(Some(12))
    );
    assert_eq!(exchange.tick(), u64::MAX);

    exchange.queue(13).unwrap();
    assert_eq!(
        exchange.acknowledge(Ack { tick: u64::MAX }),
        Err(LockstepError::TickOverflow)
    );
    assert_eq!(exchange.tick(), u64::MAX);
    assert_eq!(exchange.pending(), Some(&13));
}
