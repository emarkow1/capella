//! Initializes the ethernet peripheral and handles outgoing and incoming packets.
//!
//! `ethernet_task` brings up the stack and publishes outgoing packets.
//! Once the subscriptions are live, it spawns `incoming_task` to handle
//! received messages, so slow handling never delays publishing.
//! 
//! Shamelessly stolen from cerberus code

use defmt::warn;
use embassy_executor::Spawner;
use embassy_stm32::gpio::{Level, Output, Speed};
use embassy_stm32::{Peri, peripherals};
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::channel::Channel;
use embassy_time::{Timer, Instant};
use nereth::{NerEth, publishers, subscribers};

use crate::can::{CURRENT_CMD, LIMIT_CMD};
use crate::statemachine::{EVENT_QUEUE, EventframeState};
use crate::foc::DRIVE_DIR;

const ID: u8 = 4;

pub struct EthernetResources {
    pub phy_reset: Peri<'static, peripherals::PC3>,
    pub rng: Peri<'static, peripherals::RNG>,
    pub eth: Peri<'static, peripherals::ETH>,
    pub ref_clk: Peri<'static, peripherals::PA1>,
    pub crs: Peri<'static, peripherals::PA7>,
    pub rx_d0: Peri<'static, peripherals::PC4>,
    pub rx_d1: Peri<'static, peripherals::PC5>,
    pub tx_d0: Peri<'static, peripherals::PB12>,
    pub tx_d1: Peri<'static, peripherals::PB13>,
    pub tx_en: Peri<'static, peripherals::PB11>,
    pub sma: Peri<'static, peripherals::ETH_SMA>,
    pub mdio: Peri<'static, peripherals::PA2>,
    pub mdc: Peri<'static, peripherals::PC1>,
}

publishers! {
    CurrentInfo     => "Auriga/Current_Info", "A";
    VoltageInfo     => "Auriga/Voltage_Info", "V";
    RPMDutyInfo     => "Auriga/RPM_Duty_Info", "%";
    Faults          => "Auriga/Faults", "";
    SICTemperatures => "Auriga/SIC_Temperatures", "C";
    Temperatures    => "Auriga/Temperatures", "C";
}

subscribers! {
    ControlCurrent => "Auriga/Control_Current";
    Limits         => "Auriga/Limits";
    DriveEnable     => "Auriga/Drive_Enable";
}

/// Packets from the rest of the firmware, waiting to be published.
pub static OUTGOING: Channel<CriticalSectionRawMutex, Packet<3>, 8> = Channel::new();

/// Decoded messages received from the network, tagged with their topic.
pub static INCOMING: Channel<CriticalSectionRawMutex, Incoming, 8> = Channel::new();

/// Queues values for publishing. Never blocks; returns false if the queue is full.
pub fn try_publish(topic: PubTopic, values: [f32; 3]) -> bool {
    OUTGOING.try_send(Packet { topic, values }).is_ok()
}

#[embassy_executor::task]
pub async fn ethernet_task(spawner: Spawner, r: EthernetResources) {
    // Hold the PHY in reset for 500 ms.
    let mut phy_reset = Output::new(r.phy_reset, Level::Low, Speed::Low);
    phy_reset.set_low();
    Timer::after_millis(500).await;
    phy_reset.set_high();

    let eth = match NerEth::<ID>::new(
        spawner, r.rng, r.eth, r.ref_clk, r.crs, r.rx_d0, r.rx_d1, r.tx_d0, r.tx_d1, r.tx_en,
        r.sma, r.mdio, r.mdc,
    )
    .await
    {
        Ok(eth) => eth,
        Err(e) => {
            defmt::error!("Failed to initialize ethernet: {:?}", e);
            // faults::trigger_fault(Fault::ETHERNET_FAULT);
            return;
        }
    };

    let Some(mut publishers) = Publishers::topics(&eth).await else {
        defmt::error!("Failed to get publishers");
        // faults::trigger_fault(Fault::ETHERNET_FAULT);
        return;
    };

    // Bound to a name (not `_`) so the subscriptions stay alive for the whole task.
    let Some(_subscribers) = Subscribers::topics(&eth, INCOMING.dyn_sender()).await else {
        defmt::error!("Failed to get subscribers");
        return;
    };

    spawner.spawn(incoming_task().expect("Failed to spawn incoming_task()."));

    loop {
        let packet = OUTGOING.receive().await;
        // Failures are logged inside `send_values`.
        let _ = publishers.send_values(packet.topic, packet.values).await;
    }
}

/// Handles messages received from the network.
#[embassy_executor::task]
async fn incoming_task() {
    loop {
        let msg = INCOMING.receive().await;
        // The sender chooses how many values it sends, so check before using them.
        let &[first, second, ..] = msg.data.values.as_slice() else {
            warn!("{}: expected at least 2 values, got {}", msg.topic, msg.data.values.len());
            continue;
        };
        // A NaN would get stuck in the FOC loop's integrators.
        if !first.is_finite() || !second.is_finite() {
            warn!("{}: ignoring non-finite value", msg.topic);
            continue;
        }
        match msg.topic {
            SubTopic::ControlCurrent => {
                let (iq, id) = (first, second);
                CURRENT_CMD.lock(|c| c.set(Some((iq, id, Instant::now()))));
            }
            SubTopic::Limits => {
                let (dcl, ccl) = (first, second);
                LIMIT_CMD.lock(|l| l.set(Some((dcl, ccl, Instant::now()))));
            }
            SubTopic::DriveEnable => {
                let (enable, direction) = (first, second);
                if enable == 1.0 {
                    EVENT_QUEUE.send(EventframeState::CommsUp).await;
                } else {
                    EVENT_QUEUE.send(EventframeState::CommsDown).await;
                }
                // False = forward, True = reverse
                if direction == 1.0 {
                    DRIVE_DIR.store(true, core::sync::atomic::Ordering::Relaxed);
                } else {
                    DRIVE_DIR.store(false, core::sync::atomic::Ordering::Relaxed);
                }
            }
        }
    }
}
