#![no_std]
#![no_main]

mod dfsdm;
mod fmt;
mod can;
mod statemachine;
use crate::statemachine::*;
mod foc;
mod gate_driver;
use crate::gate_driver::*;

use core::sync;

#[cfg(not(feature = "defmt"))]
use panic_halt as _;
#[cfg(feature = "defmt")]
use {defmt_rtt as _, panic_probe as _};

use embassy_executor::Spawner;
use embassy_executor::Executor;
use embassy_stm32::{gpio::{self, Level, Output, OutputType, Speed}, pac::spi, time::mhz, wdg::IndependentWatchdog};
use embassy_stm32::{Config, bind_interrupts, dma, pac, peripherals, rcc};
use embassy_stm32::peripherals::IWDG1;
use embassy_stm32::time::{hz, khz};
use embassy_stm32::timer::complementary_pwm::{ComplementaryPwm, ComplementaryPwmPin, IdlePolarity, Ossi, Ossr};
use embassy_stm32::timer::simple_pwm::{PwmPin, SimplePwm};
use embassy_stm32::time::Hertz;
use embassy_stm32::timer::low_level::{CountingMode};
use embassy_time::Timer;
use fmt::{info, unwrap, warn};

use embassy_stm32::adc::{Adc, AdcChannel as _, AnyAdcChannel, SampleTime};
use embassy_stm32::timer::Channel;

use embassy_sync::blocking_mutex::{raw::NoopRawMutex, NoopMutex};
use embassy_embedded_hal::shared_bus::asynch::spi::{SpiDevice, SpiDeviceWithConfig};
use embassy_sync::mutex::Mutex;
use static_cell::StaticCell;
use embassy_stm32::mode::Async;
use embassy_stm32::spi::{Config as SpiConfig, Spi};

use libm;

// One entry per channel in the sequence: vrefint, PC0, PC1.
#[unsafe(link_section = ".ram_d3")]
static mut DMA_BUF: [u16; 3] = [0; 3];

// A conversion takes 3 * SDFM_OVERSAMPLING + 3 clocks and must fit in one PWM period.
// Check the clock against the modulator's datasheet.
const SDFM_CLOCK: Hertz = Hertz(20_000_000);
const SDFM_OVERSAMPLING: u32 = 64;

bind_interrupts!(struct Irqs {
    DFSDM1_FLT0 => dfsdm::InterruptHandler;
    DFSDM1_FLT1 => dfsdm::InterruptHandler;
    DFSDM1_FLT2 => dfsdm::InterruptHandler;
    DFSDM1_FLT3 => dfsdm::InterruptHandler;
    DMA1_STREAM1 => dma::InterruptHandler<peripherals::DMA1_CH1>;
    DMA1_STREAM2 => dma::InterruptHandler<peripherals::DMA1_CH2>;
    DMA1_STREAM3 => dma::InterruptHandler<peripherals::DMA1_CH3>;
});

static SPI_BUS: StaticCell<gate_driver::SpiBus> = StaticCell::new(); //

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
        Some(ComplementaryPwmPin::new(p.PB14, OutputType::PushPull)), // CHB_N
        Some(PwmPin::new(p.PE13, OutputType::PushPull)), // CHC_P
        Some(ComplementaryPwmPin::new(p.PE12, OutputType::PushPull)), // CHC_N
        None,
        None,
        khz(20),
        CountingMode::CenterAlignedUpInterrupts
    );
    
    // Idle level low for both CHx and CHxN. This is the reset default, but be explicit.
    pac::TIM1.cr2().modify(|w| {
        for ch in 0..3 {
            w.set_ois(ch, false);
            w.set_oisn(ch, false);
        }
    });
    // Keep driving the pins at their idle level when MOE = 0, instead of releasing them.
    pwm.set_off_state_selection_idle(Ossi::IDLE_LEVEL);

    // The HAL's new() already set MOE, so turn the outputs off before enabling channels.
    pwm.set_master_output_enable(false);
    for ch in [Channel::Ch1, Channel::Ch2, Channel::Ch3] {
        pwm.enable(ch);
    }
    // To set all outputs low in other circumstances
    // pwm.set_master_output_enable(false); // all six outputs low
    // pwm.set_master_output_enable(true);  // resume PWM

    // For just one phase
    // pwm.set_off_state_selection_run(Ossr::IDLE_LEVEL); // once, at setup
    // // Phase A: both low
    // pwm.set_duty(Channel::Ch1, 0);
    // pac::TIM1.ccer().modify(|w| w.set_ccne(0, false));

    // // Phase A: resume
    // pac::TIM1.ccer().modify(|w| w.set_ccne(0, true));
    let pwm_max_duty = pwm.get_max_duty() as u16;
    pwm.set_dead_time(pwm_max_duty/100); // 1% of max duty cycle, 50us * 1% = 500ns
    info!("PWM configured!");

    // Set up SDFM (DFSDM) phase and DC current sensing
    let mut currents = unwrap!(dfsdm::InverterCurrents::new(
        &p.RCC,
        p.PD3, // CKOUT
        p.PD6, // Phase A, DATIN1
        p.PE7, // Phase B, DATIN2
        p.PE4, // Phase C, DATIN3
        p.PE10, // DC, DATIN4
        Irqs,
        SDFM_CLOCK,
        SDFM_OVERSAMPLING,
    ));
    info!("DFSDM pins configured!");

    // Set up resolver excitation and reading
    let adc = Adc::new(p.ADC1);
    let readings = [0u16; 3];

    let dma = p.DMA1_CH1;
    // let mut vrefint = adc.enable_vrefint().degrade_adc();
    let cosine: AnyAdcChannel<peripherals::ADC1> = p.PA6.degrade_adc();
    let sine: AnyAdcChannel<peripherals::ADC1> = p.PB1.degrade_adc();
    let excitation: AnyAdcChannel<peripherals::ADC1> = p.PB0.degrade_adc();
    let vdc_adc: AnyAdcChannel<peripherals::ADC1>= p.PC0.degrade_adc();

    let resolver_pwm = PwmPin::new(p.PC6, OutputType::PushPull);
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
    
    info!("Resolver pins configured!");

    let mut debug_led = Output::new(p.PE15, Level::High, Speed::Low);

    // CH4 has no pin: it triggers the current sensing on TRGO2, early enough that the
    // measurement is centred on the counter reaching 0.
    let lead = currents.trigger_lead(rcc::frequency::<peripherals::TIM1>());
    pwm.set_duty(Channel::Ch4, lead);
    pwm.set_mms2(pac::timer::vals::Mms2::COMPARE_OC4);
    sync_tim1_tim8(0);
    info!("Excitation timer configured and synchronized!");

    // Set up SPI pins for gate drivers
    let mut spi_config = SpiConfig::default();
    spi_config.mode = embassy_stm32::spi::MODE_1; // the default, mode 0, is wrong for this chip
    spi_config.frequency = mhz(1);
    let gd_spi = Spi::new(p.SPI1, p.PA5, p.PD7, p.PB4, p.DMA1_CH2, p.DMA1_CH3, Irqs, spi_config);
    let spi_bus = SPI_BUS.init(Mutex::new(gd_spi));
    
    let gd_cs1 = Output::new(p.PA0, Level::High, Speed::VeryHigh);
    let gd_cs2 = Output::new(p.PA3, Level::High, Speed::VeryHigh);
    let gd_cs3 = Output::new(p.PA4, Level::High, Speed::VeryHigh);
    let gd_cs4 = Output::new(p.PB2, Level::High, Speed::VeryHigh);
    let gd_cs5 = Output::new(p.PC13, Level::High, Speed::VeryHigh);
    let gd_cs6 = Output::new(p.PE5, Level::High, Speed::VeryHigh);

    let gate_driver1 = SpiDevice::new(spi_bus, gd_cs1);
    let gate_driver2 = SpiDevice::new(spi_bus, gd_cs2);
    let gate_driver3 = SpiDevice::new(spi_bus, gd_cs3);
    let gate_driver4 = SpiDevice::new(spi_bus, gd_cs4);
    let gate_driver5 = SpiDevice::new(spi_bus, gd_cs5);
    let gate_driver6 = SpiDevice::new(spi_bus, gd_cs6);


    let (can_tx_half, can_rx_half) = can::init(can::CanPins {
    can: p.FDCAN2,
    rx: p.PB5,
    tx: p.PB6,
    });
    _spawner.spawn(
        can_handler::can_tx(
            can_tx_half,
            can::OUTGOING.dyn_receiver(),
            can::OUTGOING.dyn_sender(),
        )
        .expect("Failed to spawn ner_can::can_tx()."),
    );
    _spawner.spawn(
        can_handler::can_rx(can_rx_half, can::INCOMING.dyn_sender())
            .expect("Failed to spawn ner_can::can_rx()."),
    );
    info!("CAN Configured!");

    // Configure Watchdog
    // This should probably be the last thing we do
    let mut watchdog = IndependentWatchdog::new(p.IWDG1, 20_000);
    watchdog.unleash();
    _spawner.spawn(watchdog_task(watchdog).unwrap());
    info!("Independent watchdog configured!");

    // State Machine takes over
    _spawner.spawn(state_machine_task().unwrap());
    _spawner.spawn(gate_driver_spi_task([gate_driver1, gate_driver2, gate_driver3, gate_driver4, gate_driver5, gate_driver6]).unwrap());
    _spawner.spawn(can::can_inbox_task().unwrap());

    foc::Foc {pwm, currents, adc, dma, cosine, sine, excitation, vdc_adc}.run().await
}

fn sync_tim1_tim8(tim8_phase: u16) {
    use pac::timer::vals::{Mms, Sms, Ts};
    let (tim1, tim8) = (pac::TIM1, pac::TIM8);

    tim1.cr1().modify(|w| w.set_cen(false));
    tim8.cr1().modify(|w| w.set_cen(false));

    // Center aligned period is 2 * ARR, edge-aligned is ARR + 1
    // Make both periods exactly equal
    let tim8_period = u32::from(tim8.arr().read().arr()) + 1;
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

#[embassy_executor::task]
async fn watchdog_task(mut watchdog: IndependentWatchdog<'static, IWDG1>) {
    loop {
        Timer::after_secs(1).await;
        watchdog.pet();
    };
}