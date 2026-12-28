#![no_std]
#![no_main]

mod fmt;

#[cfg(not(feature = "defmt"))]
use panic_halt as _;
#[cfg(feature = "defmt")]
use {defmt_rtt as _, panic_probe as _};

use embassy_executor::Spawner;
use embassy_stm32::gpio::{Level, Output, Speed, OutputType};
use embassy_stm32::{Config, bind_interrupts, dma, peripherals};
use embassy_stm32::interrupt;
use embassy_stm32::time::{hz, khz};
use embassy_stm32::timer::complementary_pwm::{ComplementaryPwm, ComplementaryPwmPin};
use embassy_stm32::timer::simple_pwm::{PwmPin, SimplePwm};
use embassy_stm32::time::Hertz;
use embassy_stm32::timer::low_level::{CountingMode, Timer};
use embassy_stm32::timer::simple_pwm::PwmPin;
use embassy_stm32::pac;
use fmt::info;

use embassy_stm32::adc::{Adc, AdcChannel as _, SampleTime};
use embassy_stm32::timer::Channel;

// One entry per channel in the sequence: vrefint, PC0, PC1.
#[unsafe(link_section = ".ram_d3")]
static mut DMA_BUF: [u16; 3] = [0; 3];

bind_interrupts!(struct Irqs {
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

        config.rcc.sys = Sysclk::Pll1_P; // 400 Mhz
        config.rcc.ahb_pre = AHBPrescaler::Div2; // 200 Mhz
        config.rcc.apb1_pre = APBPrescaler::Div2; // 100 Mhz
        config.rcc.apb2_pre = APBPrescaler::Div2; // 100 Mhz
        config.rcc.apb3_pre = APBPrescaler::Div2; // 100 Mhz
        config.rcc.apb4_pre = APBPrescaler::Div2; // 100 Mhz
        config.rcc.voltage_scale = VoltageScale::Scale1;
        config.rcc.mux.adcsel = mux::Adcsel::Pll2_Q;
    }
    let p = embassy_stm32::init(config);

    // Set up FOC PWM Pins
    let mut pwm = ComplementaryPwm::new(
        p.TIM1,
        Some(PwmPin::new(p.PE9, OutputType::PushPull)), // CHA_P
        Some(PwmPin::new(p.PE8, OutputType::PushPull)), // CHA_N
        Some(PwmPin::new(p.PE11, OutputType::PushPull)), // CHB_P
        Some(PwmPin::new(p.PE10, OutputType::PushPull)), // CHB_N
        Some(PwmPin::new(p.PE13, OutputType::PushPull)), // CHC_P
        Some(PwmPin::new(p.PE12, OutputType::PushPull)), // CHC_N
        None,
        None,
        khz(20),
        CountingMode::CenterAlignedInterrupts
    );

    unsafe {
        cortex_m::peripheral::NVIC::unmask(pac::Interrupt::TIM1_UP);
    }

    // Set up SDFM (DFSDM) pins


    // Set up resolver excitation and reading
    let mut adc = Adc::new_blocking(p.ADC1, Default::default());

    let mut dma = p.DMA1_CH1;
    let mut vrefint = adc.enable_vrefint();
    let mut cosine = p.PA6.degrade_adc();
    let mut sine = p.PB1.degrade_adc();
    let mut excitation = p.PB0.degrade_adc();

    let mut resolver_pwm = PwmPin::new(p.PC6, OutputType::PushPull);
    let mut tim8 = SimplePwm::new(
        p.TIM8, 
        Some(resolver_pwm), 
        None, 
        None,
        None,
        khz(10), 
        CountingMode::Up);
    
    let mut tim8_control = tim8.channel(Channel::Ch1);
    tim8_control.enable();
    tim8_control.set_duty_cycle_fraction(1, 2);
    
    info!("Resolver Pins Configured")

    let mut debug_led = Output::new(p.PE15, Level::High, Speed::Low);
}

#[interrupt]
fn TIM1(){
    pac::TIM1.dier().modify(|w| w.set_uie(true));
    // Do FOC
}