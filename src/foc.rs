use core::f32::consts::E;
use core::sync::atomic::AtomicBool;
use core::sync::atomic::Ordering;

use defmt::*;
use embassy_stm32::adc::SampleTime;
use embassy_stm32::adc::{Adc, AdcChannel, BorrowedAdcChannel};
use embassy_stm32::mode::Blocking;
use embassy_stm32::gpio::{Output, Level};
use embassy_stm32::peripherals::{ADC1, DMA1_CH1, TIM1};
use embassy_stm32::sai::A;
use embassy_stm32::{dma, pac, Peri};
use embassy_sync::pipe::DynamicReadFuture;
use embassy_stm32::timer::complementary_pwm::ComplementaryPwm;
use embassy_time::{Duration, Instant};
use embassy_sync::blocking_mutex::{Mutex, raw::CriticalSectionRawMutex};
use libm::sqrt;
use core::cell::Cell;
use embassy_stm32::timer::Channel;


use libm::{sqrtf, cosf, sinf};
use crate::gate_driver::GD_FAULTED;
use crate::dfsdm;
use crate::dfsdm::*;
use crate::can::{CURRENT_CMD, LIMIT_CMD, CURRENTS, VDC, MOTOR_INFO};
use crate::statemachine::{EVENT_QUEUE, EventframeState};
use crate::Irqs;
use crate::resolver_pll::ResolverPll;

pub static ARMED: AtomicBool = AtomicBool::new(false);
const COMMAND_TIMEOUT: Duration = Duration::from_secs(1); //adjust timing as necessary
pub static TIMED_OUT: AtomicBool = AtomicBool::new(false);
pub static DRIVE_DIR: AtomicBool = AtomicBool::new(false); //false = forward, true = reverse

// ADC counts at zero signal. Nominal mid-scale of the 16-bit ADC, assuming the front end
// biases each signal to VREF+ / 2. Replace with measured values.
const COS_OFFSET: f32 = 32768.0;
const SIN_OFFSET: f32 = 32768.0;
const EXC_OFFSET: f32 = 32768.0;

const SCALE_16BIT: f32 = 65535.0; // 2^16 - 1, for scaling ADC counts to 0-1

// VDC constants
const VDC_OFFSET: f32 = 0.0;
const VDC_PER_COUNT: f32 = 201.02 * 3.3; //Todo: maybe fix this once I get around to hardware stuff

const ADC_FULL_COUNT: f32 = 65535.0;

const V_ALPHA: f32 = 0.05; // LPF constant for viltered voltage commands ~160Hz at 20kHz

const OVERCURRENT_THRESHOLD: f32 = 100.0; // Amps, TODO: tune this to the actual limit of the inverter

const DT: f32 = 50e-6; //for 20kHz, might downgrade to 16 or smth

const NUM_POLE_PAIRS: f32 = 4.0; // DTI F-MOT pole pairs, change if using different motor

const ASC_SPEED_THRESHOLD: f32 = 100.0; // Electrical rad/s, above this speed, a command loss will enable the ASC to prevent the motor from surging the DC bus

const LD: f32 = 243e-6; // Henries, DTI F-MOT d-axis inductance, change if using different motor
const LQ: f32 = 371e-6; // Henries, DTI F-MOT q-axis inductance, change if using different motor
const FLUX: f32 = 50.7e-3; // Webers, DTI F-MOT flux linkage, change if using different motor
const PHASE_RESISTANCE: f32 = 165.3e-3; // Ohms, DTI F-MOT phase resistance, change if using different motor

const W_MIN: f32 = 100.0; // Electrical rad/s, below this speed, regen current is limited to IQ_REGEN_MAX
const W_MAX: f32 = 1000.0; // Electrical rad/s, above this speed, regen current is not limited
const IQ_REGEN_MAX: f32 = 10.0; // Amps, maximum regen current below W_MIN
const VDC_MAX: f32 = 800.0; // Volts, maximum DC bus voltage, above this voltage, regen current is limited to CCL
const VDC_TAPER: f32 = 100.0; // Volts, above VDC_MAX - VDC_TAPER, regen current is linearly tapered to 0 at VDC_MAX

pub struct Foc<'d> {
    pub pwm: ComplementaryPwm<'d, TIM1>,
    pub currents: InverterCurrents<'d>,
    pub adc: Adc<'d, ADC1, Blocking>,
    pub dma: Peri<'d, DMA1_CH1>,
    pub cosine: BorrowedAdcChannel<'d, ADC1>,
    pub sine: BorrowedAdcChannel<'d, ADC1>,
    pub excitation: BorrowedAdcChannel<'d, ADC1>,
    pub vdc_adc: BorrowedAdcChannel<'d, ADC1>,
    pub asc: Output<'d>,
    pub asc_en: Output<'d>,
}

impl Foc<'_> {
    pub async fn run(mut self) -> ! {
        let mut readings = [0u16; 4];

        let root2_3: f32 = sqrtf(2.0/3.0);
        
        let scale = self.currents.amps_per_count();

        // PI Constants, tune later, maybe allow for changes over CAN/UART
        let q_kp: f32 = 4.66212349793;
        let q_ki: f32 = 2077.22106255;
        let d_kp: f32 = 3.05362805929;
        let d_ki: f32 = 2077.22106255;

        // PI constants for resolver PLL
        let mut resolver_pll = ResolverPll::new(
            400.0,
            0.707,
            20e3
        );
        let mut theta = 0.0_f32;
        let mut omega = 0.0_f32;

        let mut q_accumulator = 0.0_f32;
        let mut d_accumulator = 0.0_f32;



        let mut vd_filt = 0.0_f32;
        let mut vq_filt = 0.0_f32;

        let mut missed_current_reads = 0;
        loop {
            // Every path through this loop must reach this await, or no other task can run.
            let sample = self.currents.read().await;
            let limit = LIMIT_CMD.lock(|c| c.get());
            let command = CURRENT_CMD.lock(|c| c.get())
            .filter(|(_,_,at)| at.elapsed() < COMMAND_TIMEOUT);

            // Check that the currents actually got sampled
            let Ok([a, b, c, dc]) = sample else {
                missed_current_reads += 1;
                if missed_current_reads > 10 {
                    warn!("Too many missed current reads");
                    ARMED.store(false, Ordering::Release);
                    EVENT_QUEUE.send(EventframeState::SelfFault).await;
                }
                self.pwm.set_master_output_enable(false);
                q_accumulator = 0.0;
                d_accumulator = 0.0;
                continue;
            };
            missed_current_reads = 0;

            self.adc.read_sequence(
                self.dma.reborrow(),
                Irqs,
                [
                    (self.cosine.reborrow_adc(),      SampleTime::Cycles325),
                    (self.sine.reborrow_adc(),        SampleTime::Cycles325),
                    (self.excitation.reborrow_adc(),  SampleTime::Cycles325),
                    (self.vdc_adc.reborrow_adc(),     SampleTime::Cycles325),

                ].into_iter(),
                None, // software trigger
                &mut readings,
            ).await;

            let [cos_count, sin_count, exc_count, vdc_raw_count] = readings;
            let vdc = f32::from(vdc_raw_count) * VDC_PER_COUNT;

            if (vdc < 10.0 || vdc > 800.0) && ARMED.load(Ordering::Acquire) {
                warn!("Bus voltage out of range: {} V", vdc);
                ARMED.store(false, Ordering::Release);
                EVENT_QUEUE.send(EventframeState::SelfFault).await;
            }

            // Only run when armed and fault free, with a fresh command and bus voltage.
            // Checked after the awaits above so that the result is current. The break flags are
            // set by hardware, so they catch a fault before the fault watcher has run.
            let ready = ARMED.load(Ordering::Acquire)
                && !GD_FAULTED.load(Ordering::Acquire)
                && !break_tripped();

            // Update the resolver phase angle using a simple PLL
            // let theta = resolver_angle(sin, cos, exc);
            

            let mut sin = (f32::from(sin_count) - SIN_OFFSET) / SCALE_16BIT * 2.0;
            let mut cos = (f32::from(cos_count) - COS_OFFSET) / SCALE_16BIT * 2.0;
            if f32::from(exc_count) < EXC_OFFSET {
                sin = -sin;
                cos = -cos;
            }            
            resolver_pll.update(sin, cos);
            theta = resolver_pll.angle() * NUM_POLE_PAIRS; // Electrical angle, scaled by number of pole pairs
            omega = resolver_pll.velocity() * NUM_POLE_PAIRS; // Electrical angular velocity, scaled by number of pole pairs
             
            let [ia_meas, ib_meas, ic_meas, idc_meas] = [a, b, c, dc].map(|x| x as f32 * scale);
            if (idc_meas.abs() > OVERCURRENT_THRESHOLD) || (ia_meas.abs() > OVERCURRENT_THRESHOLD) || (ib_meas.abs() > OVERCURRENT_THRESHOLD) || (ic_meas.abs() > OVERCURRENT_THRESHOLD) {
                ARMED.store(false, Ordering::Release);
                EVENT_QUEUE.send(EventframeState::SelfFault).await;
            }
            let shift = 2.0 * core::f32::consts::PI / 3.0;
            let [(s0, c0), (s1, c1), (s2, c2)] =
                [theta, theta - shift, theta + shift].map(libm::sincosf);

            MOTOR_INFO.lock(|c| c.set(Some((theta, omega, 0.0)))); //ngl i don't care about the duty cycle, it's just there because the dti has it
            CURRENTS.lock(|c| c.set(Some([ia_meas, ib_meas, ic_meas, idc_meas])));
            VDC.lock(|c| c.set(Some(vdc)));

            let (true, Some((mut iq_ref, mut id_ref, _)), Some((dcl, ccl, _))) = (ready, command, limit) else {
                self.pwm.set_master_output_enable(false);
                if omega.abs() > ASC_SPEED_THRESHOLD {
                    enable_asc(&mut self);
                }
                // reset PI integrators
                q_accumulator = 0.0;
                d_accumulator = 0.0;

                EVENT_QUEUE.send(EventframeState::CommsDown).await;
                continue;
            };
            disable_asc(&mut self);
            EVENT_QUEUE.send(EventframeState::CommsUp).await;

            let dir = DRIVE_DIR.load(Ordering::Acquire);
            let mut speed_drive = omega / (2.0 * core::f32::consts::PI) * 60.0 / NUM_POLE_PAIRS; // RPM
            if dir {
                iq_ref = -iq_ref;
                speed_drive = -speed_drive;
            }

            if iq_ref < 0.0 {
                let speed = ((speed_drive - W_MIN) / (W_MAX - W_MIN)).clamp(0.0, 1.0);
                iq_ref = iq_ref.max(-IQ_REGEN_MAX) * speed;
            }

            let ccl_scaled = ccl * ((VDC_MAX - vdc) / VDC_TAPER).clamp(0.0, 1.0);

            let k = dc_limit_scale(iq_ref * vq_filt + id_ref * vd_filt, vdc, dcl, ccl_scaled);
            iq_ref *= k;
            id_ref *= k;

            let id_meas = root2_3 * (ia_meas * c0 + ib_meas * c1 + ic_meas * c2);
            let iq_meas = -root2_3 * (ia_meas * s0 + ib_meas * s1 + ic_meas * s2);

            let d_error = id_ref - id_meas;
            let q_error = iq_ref - iq_meas;
            let d_int = d_accumulator + d_ki * d_error * DT;
            let q_int = q_accumulator + q_ki * q_error * DT;
            let mut vd = d_kp * d_error + d_int;
            let mut vq = q_kp * q_error + q_int;

            // Vd = vd_pi - w*Lq*iq
            // Vq = vq_pi + w*(Ld*id + flux) scale flux linkage accordingly
            vd -= omega * LQ * iq_meas;
            vq += omega * (LD * id_meas + FLUX);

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

            vd_filt += V_ALPHA * (vd - vd_filt);
            vq_filt += V_ALPHA * (vq - vq_filt);


            let v = [(s0, c0), (s1, c1), (s2, c2)].map(|(s, c)| root2_3 * (vd * c - vq * s));

            let max_duty = self.pwm.get_max_duty() as f32;
            for (ch, d) in [Channel::Ch1, Channel::Ch2, Channel::Ch3].into_iter().zip(svpwm(v, vdc)) {
                self.pwm.set_duty(ch, (d * max_duty) as u32);
            }
            self.pwm.set_master_output_enable(true);
        }
    }
}

/// Whether nFLT1 (BKIN) or nFLT2 (BKIN2) has shut off the PWM since the last `clear_break`.
pub fn break_tripped() -> bool {
    let sr = pac::TIM1.sr().read();
    sr.bif(0) || sr.bif(1)
}

/// Clears the break flags. Has no effect on a break input that is still active.
pub fn clear_break() {
    // Writing 0 clears a flag and writing 1 leaves it alone.
    pac::TIM1.sr().write(|w| {
        w.0 = !0;
        w.set_bif(0, false);
        w.set_bif(1, false);
    });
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

/// Factor (0 to 1) that keeps the DC bus current within the limits
/// Positive power discharges the bus, negative power charges it.
/// Limits are positive magnitudes
fn dc_limit_scale(power: f32, vdc: f32, dcl: f32, ccl: f32) -> f32 {
    let limit = if power >= 0.0 {
        dcl
    } else {
        ccl
    };
    let p_max = limit.max(0.0) * vdc;
    let p = power.abs();
    if p > p_max {
        p_max / p
    } else {
        1.0
    }
}

/// Turn on the ASC (Active Switching Control) pin.
pub fn enable_asc(foc: &mut Foc<'_>) {
    foc.asc_en.set_level(Level::High);
    foc.asc.set_level(Level::High);
}

/// Turn off the ASC (Active Switching Control) pin.
pub fn disable_asc(foc: &mut Foc<'_>) {
    foc.asc_en.set_level(Level::Low);
    foc.asc.set_level(Level::Low);
}

#[embassy_executor::task]
pub async fn foc_task(foc: Foc<'static>) -> ! {
    foc.run().await
}