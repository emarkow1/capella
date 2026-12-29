use core::sync::atomic::AtomicBool;
use core::sync::atomic::Ordering;

use crate::dfsdm;
use crate::dfsdm::*;
use crate::can::CURRENT_CMD;
use crate::Irqs;

use defmt::*;
use embassy_stm32::adc::SampleTime;
use embassy_stm32::adc::{Adc, AdcChannel, AnyAdcChannel};
use embassy_stm32::peripherals::{ADC1, DMA1_CH1, TIM1};
use embassy_stm32::{dma, Peri};
use embassy_sync::pipe::DynamicReadFuture;
use embassy_stm32::timer::complementary_pwm::ComplementaryPwm;
use embassy_time::Duration;

pub static ARMED: AtomicBool = AtomicBool::new(false);
const COMMAND_TIMEOUT: Duration = Duration::from_millis(100); //adjust timing as necessary

// ADC counts at zero signal. Nominal mid-scale of the 16-bit ADC, assuming the front end
// biases each signal to VREF+ / 2. Replace with measured values.
const COS_OFFSET: f32 = 32768.0;
const SIN_OFFSET: f32 = 32768.0;
const EXC_OFFSET: f32 = 32768.0;

pub struct Foc<'d> {
    pub pwm: ComplementaryPwm<'d, TIM1>,
    pub currents: InverterCurrents<'d>,
    pub adc: Adc<'d, ADC1>,
    pub dma: Peri<'d, DMA1_CH1>,
    pub cosine: AnyAdcChannel<'d, ADC1>,
    pub sine: AnyAdcChannel<'d, ADC1>,
    pub excitation: AnyAdcChannel<'d, ADC1>,
}

impl Foc<'_> {
    pub async fn run(mut self) -> ! {
        let mut readings = [0u16; 3];
        
        // PI Constants, placeholders, tune later, maybe allow for changes over CAN/UART
        let q_kp: f32 = 1.0;
        let q_ki: f32 = 1.0;
        let d_kp: f32 = 1.0;
        let d_ki: f32 = 1.0;
        
        loop {
            let sample = self.currents.read().await;
            let command = CURRENT_CMD.lock(|c| c.get())
            .filter(|(_,_,at)| at.elapsed() < COMMAND_TIMEOUT);

            // Check that the inverter is armed
            let (true, Some((iq_ref, id_ref, _))) = (
                ARMED.load(Ordering::Acquire), command)
            else {
                self.pwm.set_master_output_enable(false);
                // reset PI integrators
                continue
            };

            // Check that the currents actually got sampled
            let Ok([a, b, c, dc]) = sample else {
                continue;
            };
            self.adc.read(
                self.dma.reborrow(),
                Irqs,
                [
                    (&mut self.cosine,      SampleTime::CYCLES32_5),
                    (&mut self.sine,        SampleTime::CYCLES32_5),
                    (&mut self.excitation,  SampleTime::CYCLES32_5),

                ].into_iter(),
                &mut readings,
            ).await;

            let [cos, sin, exc] = readings;
            let theta = resolver_angle(sin, cos, exc);
            
        }
    }
}

/// Electrical angle of the resolver in radians, from -pi to pi, from raw ADC counts.
fn resolver_angle(sin: u16, cos: u16, exc: u16) -> f32 {
    let s = f32::from(sin) - SIN_OFFSET;
    let c = f32::from(cos) - COS_OFFSET;

    // Sine and cosine are both modulated by the excitation, so its negative half-cycle
    // flips both signs and would put the angle off by pi.
    if f32::from(exc) < EXC_OFFSET {
        libm::atan2f(-s, -c)
    } else {
        libm::atan2f(s, c)
    }
}
