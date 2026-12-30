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
use embassy_time::{Duration, Instant};
use embassy_sync::blocking_mutex::{Mutex, raw::CriticalSectionRawMutex};
use core::cell::Cell;
use embassy_stm32::timer::Channel;

use libm::{sqrtf, cosf, sinf};

pub static ARMED: AtomicBool = AtomicBool::new(false);
const COMMAND_TIMEOUT: Duration = Duration::from_millis(100); //adjust timing as necessary

/// Latest DC bus voltage in volts and when it was measured, from the gate driver SPI task.
/// The outputs stay off while it is missing, stale or below VDC_MIN.
pub static VDC: Mutex<CriticalSectionRawMutex, Cell<Option<(f32, Instant)>>> = Mutex::new(Cell::new(None));
const VDC_TIMEOUT: Duration = Duration::from_millis(10); // placeholder, a few SPI polling periods
const VDC_MIN: f32 = 10.0; // placeholder

// ADC counts at zero signal. Nominal mid-scale of the 16-bit ADC, assuming the front end
// biases each signal to VREF+ / 2. Replace with measured values.
const COS_OFFSET: f32 = 32768.0;
const SIN_OFFSET: f32 = 32768.0;
const EXC_OFFSET: f32 = 32768.0;

// VDC constants
const VDC_OFFSET: f32 = 0.0;
const VDC_PER_COUNT: f32 = 201.02; //Todo: maybe fix this once I get around to hardware stuff

const ADC_FULL_COUNT: f32 = 65535.0;


const DT: f32 = 50e-6; //for 20kHz, might downgrade to 16 or smth

pub struct Foc<'d> {
    pub pwm: ComplementaryPwm<'d, TIM1>,
    pub currents: InverterCurrents<'d>,
    pub adc: Adc<'d, ADC1>,
    pub dma: Peri<'d, DMA1_CH1>,
    pub cosine: AnyAdcChannel<'d, ADC1>,
    pub sine: AnyAdcChannel<'d, ADC1>,
    pub excitation: AnyAdcChannel<'d, ADC1>,
    pub vdc_adc: AnyAdcChannel<'d, ADC1>,
}

impl Foc<'_> {
    pub async fn run(mut self) -> ! {
        let mut readings = [0u16; 4];

        let root2_3: f32 = sqrtf(2.0/3.0);
        let pi_32 = core::f32::consts::PI;
        
        let scale = self.currents.amps_per_count();
        // PI Constants, placeholders, tune later, maybe allow for changes over CAN/UART
        let q_kp: f32 = 1.0;
        let q_ki: f32 = 1.0;
        let d_kp: f32 = 1.0;
        let d_ki: f32 = 1.0;

        let mut q_accumulator = 0.0_f32;
        let mut d_accumulator = 0.0_f32;
        loop {
            let sample = self.currents.read().await;
            let command = CURRENT_CMD.lock(|c| c.get())
            .filter(|(_,_,at)| at.elapsed() < COMMAND_TIMEOUT);

            let bus = VDC.lock(|v| v.get())
            .filter(|(v, at)| *v >= VDC_MIN && at.elapsed() < VDC_TIMEOUT);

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
                    (&mut self.vdc_adc,     SampleTime::CYCLES32_5),

                ].into_iter(),
                &mut readings,
            ).await;

            let [cos, sin, exc, vdc_raw] = readings;
            let vdc = f32::from(vdc_raw)/ADC_FULL_COUNT * VDC_PER_COUNT;

            // Check that the inverter is armed, with a fresh command and bus voltage
            let (true, Some((iq_ref, id_ref, _)), Some((vdc, _))) = (
                ARMED.load(Ordering::Acquire), command, bus)
            else {
                self.pwm.set_master_output_enable(false);
                // reset PI integrators
                q_accumulator = 0.0;
                d_accumulator = 0.0;
                continue
            };

            let theta = resolver_angle(sin, cos, exc);
            
            let [ia_meas, ib_meas, ic_meas] = [a, b, c].map(|x| x as f32 * scale);
            let shift = 2.0 * core::f32::consts::PI / 3.0;
            let [(s0, c0), (s1, c1), (s2, c2)] =
                [theta, theta - shift, theta + shift].map(libm::sincosf);

            let id_meas = root2_3 * (ia_meas * c0 + ib_meas * c1 + ic_meas * c2);
            let iq_meas = -root2_3 * (ia_meas * s0 + ib_meas * s1 + ic_meas * s2);

            let d_error = id_ref - id_meas;
            let q_error = iq_ref - iq_meas;
            let d_int = d_accumulator + d_ki * d_error * DT;
            let q_int = q_accumulator + q_ki * q_error * DT;
            let mut vd = d_kp * d_error + d_int;
            let mut vq = q_kp * q_error + q_int;

            // Todo: Cross coupling decoupling
            // Vd = vd_pi - w*Lq*iq
            // Vq = vq_pi + w*(Ld*id + flux) scale flux linkage accordingly

            // Linear SVPWM limit with this sqrt(2/3) scaling: |Vdq| <= Vdc / sqrt(2)
            let v_max = vdc * core::f32::consts::FRAC_1_SQRT_2;
            let mag = sqrtf(vd * vd + vq * vq);
            if mag > v_max {
                vd *= v_max / mag;
                vq *= v_max / mag;
            } else {
                // Only integrate when not saturated (anti-windup)
                d_accumulator = d_int;
                q_accumulator = q_int;
            }

            let v = [(s0, c0), (s1, c1), (s2, c2)].map(|(s, c)| root2_3 * (vd * c - vq * s));

            let max_duty = self.pwm.get_max_duty() as f32;
            for (ch, d) in [Channel::Ch1, Channel::Ch2, Channel::Ch3].into_iter().zip(svpwm(v, vdc)) {
                self.pwm.set_duty(ch, (d * max_duty) as u32);
            }
            self.pwm.set_master_output_enable(true);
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

/// Phase voltages to duty cycles (0 to 1).
fn svpwm(v: [f32; 3], vdc: f32) -> [f32; 3] {
    let max = v[0].max(v[1]).max(v[2]);
    let min = v[0].min(v[1]).min(v[2]);
    let mid = 0.5 * (max + min);
    v.map(|x| (0.5 + (x - mid) / vdc).clamp(0.0, 1.0))
}

fn get_dc_volts(vdc: u16) -> f32 {
    let v = f32::from(vdc) - VDC_OFFSET;
    v 
}