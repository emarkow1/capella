use core::sync::atomic::Ordering;

use defmt::warn;
use embassy_stm32::pac::comp::regs::Or;
use embassy_sync::blocking_mutex::raw::{CriticalSectionRawMutex};
use embassy_sync::channel::Channel;

use crate::foc::{self, ARMED};
use crate::can;
use crate::can::{send_can_message};

#[derive(Debug, Clone, Copy, PartialEq, Eq, defmt::Format)]
enum State {
    Preparation,
    Armed,
    SupervisoryFault,
    SelfFault
}

#[derive(Debug, PartialEq, defmt::Format)]
pub enum EventframeState {
    CommsUp,
    CommsDown,
    SupervisoryFault,
    SupervisoryFaultCleared,
    SelfFault,
    SelfFaultCleared
}

const QUEUE_SIZE: usize = 24;
pub static EVENT_QUEUE: Channel<CriticalSectionRawMutex, EventframeState, QUEUE_SIZE> = Channel::new();

fn next_state(
    state: State,
    event: EventframeState,
    awaiting_contact: bool,
    self_fault: bool,
    supervisory_fault: bool
) -> State {
    use EventframeState::*;

    match (state, event) {
        _ if awaiting_contact => State::Preparation,
        _ if self_fault => State::SelfFault,
        _ if supervisory_fault => State::SupervisoryFault,
        (State::Armed, CommsDown) => State::SupervisoryFault,
        (State::Armed, SupervisoryFault) => State::SupervisoryFault,
        (State::Preparation, CommsUp) => State::Armed,
        (State::SupervisoryFault, SupervisoryFaultCleared) => State::Preparation,
        (State::SupervisoryFault, _) => State::SupervisoryFault,
        (State::SelfFault, SelfFaultCleared) => State::Preparation,
        (State::SelfFault, _) => State::SelfFault,
        _ => state
    }
}

#[embassy_executor::task]
pub async fn state_machine_task() -> ! { //TODO: Put all the peripherals in here I think??
    let mut state = State::Preparation;
    let mut self_fault = false;
    let mut supervisory_fault = false;
    let mut awaiting_contact = true;

    loop {
        let event = EVENT_QUEUE.receive().await;
        match event {
            EventframeState::CommsUp => awaiting_contact = false,
            EventframeState::CommsDown => awaiting_contact = true,
            EventframeState::SupervisoryFault => supervisory_fault = true, // What to do here???
            EventframeState::SupervisoryFaultCleared => supervisory_fault = false,
            EventframeState::SelfFault => self_fault = true,
            EventframeState::SelfFaultCleared => self_fault = false
        }

        let new = next_state(state, event, awaiting_contact, self_fault, supervisory_fault);
        if new != state {
            if state == State::SelfFault {
                warn!("Exiting self fault state")
            }
            if state == State::SupervisoryFault {
                warn!("Exiting supervisory fault state")
            }
            if state == State::Preparation {
                warn!("Exiting preparation state")
            }
            if new == State::SelfFault {
                warn!("Entering self fault state")
            }
            if new == State::SupervisoryFault {
                warn!("Entering supervisory fault state")
            }
            if state == State::Armed && new == State::Preparation {
                warn!("Comms Timeout. Entering preparation state")

            }
            state = new;
        }
        ARMED.store(state == State::Armed, Ordering::Release);

    }
}