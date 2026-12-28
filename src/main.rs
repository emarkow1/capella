#![no_std]
#![no_main]

mod dfsdm;
mod fmt;

use core::sync;

#[cfg(not(feature = "defmt"))]
use panic_halt as _;
#[cfg(feature = "defmt")]
use {defmt_rtt as _, panic_probe as _};

use embassy_executor::Spawner;
use embassy_stm32::gpio::{Level, Output, Speed, OutputType};
use embassy_stm32::{Config, bind_interrupts, dma, pac, peripherals, rcc};
use embassy_stm32::time::{hz, khz};
use embassy_stm32::timer::complementary_pwm::{ComplementaryPwm, ComplementaryPwmPin};
use embassy_stm32::timer::simple_pwm::{PwmPin, SimplePwm};
use embassy_stm32::time::Hertz;
use embassy_stm32::timer::low_level::{CountingMode, Timer};
use fmt::{info, unwrap, warn};

use embassy_stm32::adc::{Adc, AdcChannel as _, AnyAdcChannel, SampleTime};
use embassy_stm32::timer::Channel;

use libm;

// One entry per channel in the sequence: vrefint, PC0, PC1.
#[unsafe(link_section = ".ram_d3")]
static mut DMA_BUF: [u16; 3] = [0; 3];

// A conversion takes 3 * SDFM_OVERSAMPLING + 3 clocks and must fit in one PWM period.
// Check the clock against the modulator's datasheet.
const SDFM_CLOCK: Hertz = Hertz(20_000_000);
const SDFM_OVERSAMPLING: u32 = 64;

// ADC counts at zero signal. Nominal mid-scale of the 16-bit ADC, assuming the front end
// biases each signal to VREF+ / 2. Replace with measured values.
const COS_OFFSET: f32 = 32768.0;
const SIN_OFFSET: f32 = 32768.0;
const EXC_OFFSET: f32 = 32768.0;

bind_interrupts!(struct Irqs {
    DFSDM1_FLT0 => dfsdm::InterruptHandler;
    DFSDM1_FLT1 => dfsdm::InterruptHandler;
    DFSDM1_FLT2 => dfsdm::InterruptHandler;
    DFSDM1_FLT3 => dfsdm::InterruptHandler;
    DMA1_STREAM1 => dma::InterruptHandler<peripherals::DMA1_CH1>;
});

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let mut config = Config::default();
    {
        use embassy_stm32::rcc::*;
        config.rcc.hse = Some(Hse{
            freq: Hertz(25_000_000),
            mode: HseMode::Oscillator,
        });
        config.rcc.pll1 = Some(Pll {
            source: PllSource::HSE,
            prediv: PllPreDiv::DIV5,
            mul: PllMul::MUL160,
            divp: Some(PllDiv::DIV2),
            divq: Some(PllDiv::DIV4),
            divr: Some(PllDiv::DIV8),
        });
        config.rcc.pll2 = Some(Pll {
            source: PllSource::HSE,
            prediv: PllPreDiv::DIV5,
            mul: PllMul::MUL80,
            divp: Some(PllDiv::DIV4),
            divq: Some(PllDiv::DIV4),
            divr: Some(PllDiv::DIV2),
        });

        config.rcc.sys = Sysclk::PLL1_P; // 400 Mhz
        config.rcc.ahb_pre = AHBPrescaler::DIV2; // 200 Mhz
        config.rcc.apb1_pre = APBPrescaler::DIV2; // 100 Mhz
        config.rcc.apb2_pre = APBPrescaler::DIV2; // 100 Mhz
        config.rcc.apb3_pre = APBPrescaler::DIV2; // 100 Mhz
        config.rcc.apb4_pre = APBPrescaler::DIV2; // 100 Mhz
        config.rcc.voltage_scale = VoltageScale::Scale1;
        config.rcc.mux.adcsel = mux::Adcsel::PLL2_P;
    }
    let p = embassy_stm32::init(config);

    // Set up FOC PWM Pins
    let mut pwm = ComplementaryPwm::new(
        p.TIM1,
        Some(PwmPin::new(p.PE9, OutputType::PushPull)), // CHA_P
        Some(ComplementaryPwmPin::new(p.PE8, OutputType::PushPull)), // CHA_N
        Some(PwmPin::new(p.PE11, OutputType::PushPull)), // CHB_P
        Some(ComplementaryPwmPin::new(p.PE10, OutputType::PushPull)), // CHB_N
        Some(PwmPin::new(p.PE13, OutputType::PushPull)), // CHC_P
        Some(ComplementaryPwmPin::new(p.PE12, OutputType::PushPull)), // CHC_N
        None,
        None,
        khz(20),
        CountingMode::CenterAlignedUpInterrupts
    );

    // Set up SDFM (DFSDM) phase and DC current sensing
    let mut currents = unwrap!(dfsdm::InverterCurrents::new(
        &p.RCC,
        p.PD3, // CKOUT
        p.PD6, // Phase A, DATIN1
        p.PE7, // Phase B, DATIN2
        p.PE4, // Phase C, DATIN3
        p.PC0, // DC, DATIN4
        Irqs,
        SDFM_CLOCK,
        SDFM_OVERSAMPLING,
    ));

    // Set up resolver excitation and reading
    let mut adc = Adc::new(p.ADC1);
    let mut readings = [0u16; 3];

    let mut dma = p.DMA1_CH1;
    // let mut vrefint = adc.enable_vrefint().degrade_adc();
    let mut cosine: AnyAdcChannel<peripherals::ADC1> = p.PA6.degrade_adc();
    let mut sine: AnyAdcChannel<peripherals::ADC1> = p.PB1.degrade_adc();
    let mut excitation: AnyAdcChannel<peripherals::ADC1> = p.PB0.degrade_adc();

    let mut resolver_pwm = PwmPin::new(p.PC6, OutputType::PushPull);
    let mut tim8 = SimplePwm::new(
        p.TIM8, 
        Some(resolver_pwm), 
        None, 
        None,
        None,
        khz(20), 
        CountingMode::EdgeAlignedUp);
    
    let mut tim8_control = tim8.channel(Channel::Ch1);
    tim8_control.enable();
    tim8_control.set_duty_cycle_fraction(1, 2);
    
    info!("Resolver Pins Configured");

    let mut debug_led = Output::new(p.PE15, Level::High, Speed::Low);

    // CH4 has no pin: it triggers the current sensing on TRGO2, early enough that the
    // measurement is centred on the counter reaching 0.
    let lead = currents.trigger_lead(rcc::frequency::<peripherals::TIM1>());
    pwm.set_duty(Channel::Ch4, lead);
    pwm.set_mms2(pac::timer::vals::Mms2::COMPARE_OC4);
    sync_tim1_tim8(0);

    loop {
        // Sample phase currents and DC current.
        match currents.read().await {
            Ok([_a, _b, _c, _dc]) => {
                // Do FOC
                adc.read(
                    dma.reborrow(),
                    Irqs,
                    [
                        (&mut cosine, SampleTime::CYCLES32_5),
                        (&mut sine, SampleTime::CYCLES32_5),
                        (&mut excitation, SampleTime::CYCLES32_5),
                    ]
                    .into_iter(),
                    &mut readings,
                ).await;

                let [cos, sin, exc] = readings;
                let theta = resolver_angle(sin, cos, exc);
            }
            Err(dfsdm::Overrun) => warn!("Missed a current sample"),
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

fn sync_tim1_tim8(tim8_phase: u16) {
    use pac::timer::vals::{Mms, Sms, Ts};
    let (tim1, tim8) = (pac::TIM1, pac::TIM8);

    tim1.cr1().modify(|w| w.set_cen(false));
    tim8.cr1().modify(|w| w.set_cen(false));

    // Center aligned period is 2 * ARR, edge-aligned is ARR + 1
    // Make both periods exactly equal
    let tim8_period = u32::from(tim8.arr().read()) + 1;
    defmt::assert!(tim8_period % 2 == 0);
    tim1.arr().write(|w| w.set_arr((tim8_period / 2) as u16));

    // load the new period and reset both counters
    tim1.egr().write(|w| w.set_ug(true));
    tim8.egr().write(|w| w.set_ug(true));
    tim8.cnt().write(|w| w.set_cnt(tim8_phase));

    // TIM1 outputs its enable bit on TRGO; TIM8 starts on it (ITR0 = TIM1)
    tim1.cr2().modify(|w| w.set_mms(Mms::ENABLE));
    tim8.smcr().modify(|w| w.set_ts(Ts::ITR0));
    tim8.smcr().modify(|w| w.set_sms(Sms::TRIGGER_MODE));

    tim1.cr1().modify(|w| w.set_cen(true));
}