use can_handler::{ExtFilter, NerCan, StdFilter};
use cangen::{CanMessage, Msg, ToCanFrame};
use core::fmt::Debug;
use defmt::{debug, warn};
use embassy_stm32::can::{frame, CanRx, CanTx, Frame};
use embassy_stm32::{Peri, bind_interrupts, can, peripherals};
use embassy_sync::blocking_mutex::raw::ThreadModeRawMutex;
use embassy_sync::channel::Channel;
use embassy_time::{Duration, Instant, Ticker};
use core::cell::Cell;
use embassy_sync::blocking_mutex::{Mutex, raw::CriticalSectionRawMutex};

use crate::statemachine;
use crate::statemachine::EventframeState;
use crate::statemachine::EVENT_QUEUE;
use crate::foc::{DRIVE_DIR};

bind_interrupts!(struct IrqsCan {
    FDCAN2_IT0 => can::IT0InterruptHandler<peripherals::FDCAN2>;
    FDCAN2_IT1 => can::IT1InterruptHandler<peripherals::FDCAN2>;
});

/// Capacity of each CAN channel, in `Frame`s.
pub const CHANNEL_SIZE: usize = 256;

/// Frames received off the bus, waiting to be parsed by the rest of the program.
pub static INCOMING: Channel<ThreadModeRawMutex, Frame, CHANNEL_SIZE> = Channel::new();
/// Frames queued by the program, waiting to go out on the bus.
pub static OUTGOING: Channel<ThreadModeRawMutex, Frame, CHANNEL_SIZE> = Channel::new();

pub static CURRENTS: Mutex<CriticalSectionRawMutex, Cell<Option<[f32; 4]>>> = Mutex::new(Cell::new(None));
pub static CURRENT_CMD: Mutex<CriticalSectionRawMutex, Cell<Option<(f32, f32, Instant)>>> = Mutex::new(Cell::new(None));
pub static LIMIT_CMD: Mutex<CriticalSectionRawMutex, Cell<Option<(f32, f32, Instant)>>> = Mutex::new(Cell::new(None));
pub static PHASE_VOLTAGES: Mutex<CriticalSectionRawMutex, Cell<Option<[f32; 3]>>> = Mutex::new(Cell::new(None));
pub static VDC: Mutex<CriticalSectionRawMutex, Cell<Option<f32>>> = Mutex::new(Cell::new(None));
pub static TRANSISTOR_TEMPS: Mutex<CriticalSectionRawMutex, Cell<Option<[f32; 6]>>> = Mutex::new(Cell::new(None));
pub static MOTOR_INFO: Mutex<CriticalSectionRawMutex, Cell<Option<(f32, f32, f32)>>> = Mutex::new(Cell::new(None));

pub async fn send_can_message(frame: Frame) {
    OUTGOING.send(frame).await;
}
/// Peripherals the CAN bus is wired to.
pub struct CanPins {
    pub can: Peri<'static, peripherals::FDCAN2>,
    pub rx: Peri<'static, peripherals::PB5>,
    pub tx: Peri<'static, peripherals::PB6>,
}
pub fn init(pins: CanPins) -> (CanTx<'static>, CanRx<'static>) {
    let configurator = can::CanConfigurator::new(pins.can, pins.rx, pins.tx, IrqsCan);

    let can = NerCan::init(configurator)
        .with_standard_filters(&[
            StdFilter {
                slot: can::filter::StandardFilterSlot::_0,
                id1: cangen::ControlCurrent::ID,
                id2: None,
            },
            StdFilter {
                slot: can::filter::StandardFilterSlot::_1,
                id1: cangen::Limits::ID,
                id2: None,
            },
            StdFilter {
                slot: can::filter::StandardFilterSlot::_2,
                id1: cangen::DriveEnable::ID,
                id2: None,
            },
        ]);
    let (tx, rx, _props) = can.start();

    (tx, rx)
}

#[embassy_executor::task]
pub async fn can_inbox_task() -> ! {
    let boot_time: Instant = Instant::now();

    loop {
        let frame = INCOMING.receive().await;
        match Msg::decode(&frame) {
            Some(Msg::DriveEnable(m)) => {
                if m.drive_enable() == 1 {
                    EVENT_QUEUE.send(EventframeState::CommsUp).await;
                } else {
                    EVENT_QUEUE.send(EventframeState::CommsDown).await;
                }
                // False = forward, True = reverse
                if m.drive_direction() == 1 {
                    DRIVE_DIR.store(true, core::sync::atomic::Ordering::Relaxed);
                } else {
                    DRIVE_DIR.store(false, core::sync::atomic::Ordering::Relaxed);
                }
            }
            Some(Msg::ControlCurrent(m)) => {
                let iq: f32 = m.q_current();
                let id: f32 = m.d_current();
                CURRENT_CMD.lock(|c|
                     c.set(Some((iq, id, Instant::now()))));
            }
            Some(Msg::Limits(m)) => {
                let dcl: f32 = m.dcl();
                let ccl: f32 = m.ccl();
                LIMIT_CMD.lock(|c| 
                    c.set(Some((dcl, ccl, Instant::now()))));
                warn!("Limits Changed!!!\nDCL: {} A\nCCL: {} A", dcl, ccl)
            }
            Some(_) => {
                warn!("Unknown ID. Somthing is wrong with the filters. ");
            }
            None => {
                warn!("Did not receive CAN Frame.");
            }
        };
    }
}

#[embassy_executor::task]
pub async fn can_telemetry_task() -> ! {
    let mut ticker = Ticker::every(Duration::from_millis(10));
    loop {
        ticker.next().await;
        let currents = CURRENTS.lock(|c| c.get());
        if let Some([ia, ib, ic, idc]) = currents {
            let msg = cangen::CurrentInfo::new()
                .with_phase_a_current(ia)
                .with_phase_b_current(ib)
                .with_phase_c_current(ic)
                .with_dc_current(idc);
            send_can_message(msg.to_can_frame()).await;
        }
        let phase_voltages = PHASE_VOLTAGES.lock(|c| c.get());
        let vdc = VDC.lock(|c| c.get());
        if let (Some([va, vb, vc]), Some(vdc)) = (phase_voltages, vdc) {
            let msg = cangen::VoltageInfo::new()
                .with_phase_a_voltage(va)
                .with_phase_b_voltage(vb)
                .with_phase_c_voltage(vc)
                .with_dc_voltage(vdc);
            send_can_message(msg.to_can_frame()).await;
        }
        let transistor_temps = TRANSISTOR_TEMPS.lock(|c| c.get());
        if let Some([t1, t2, t3, t4, t5, t6]) = transistor_temps {
            let msg_a = cangen::SicATemperatures::new()
                .with_sic_a_low_temp(t1)
                .with_sic_a_high_temp(t2);
            let msg_b = cangen::SicBTemperatures::new()
                .with_sic_b_low_temp(t3)
                .with_sic_b_high_temp(t4);
            let msg_c = cangen::SicCTemperatures::new()
                .with_sic_c_low_temp(t5)
                .with_sic_c_high_temp(t6);
            send_can_message(msg_a.to_can_frame()).await;
            send_can_message(msg_b.to_can_frame()).await;
            send_can_message(msg_c.to_can_frame()).await;

        }
        let motor_info = MOTOR_INFO.lock(|c| c.get());
        if let Some((mut theta, omega, duty_cycle)) = motor_info {
            theta = (theta * 180.0 / core::f32::consts::PI) % 360.0; // convert to degrees
            let rpm = omega * 60.0 / (2.0 * core::f32::consts::PI);
            let msg = cangen::RpmDutyInfo::new()
                .with_electrical_angle(theta)
                .with_ERPM(rpm as i16)
                .with_duty_cycle(duty_cycle);
            send_can_message(msg.to_can_frame()).await;
        }
    }
}