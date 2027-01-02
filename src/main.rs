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
use crate::foc::*;
mod resolver_pll;
mod ethernet;
use crate::ethernet::*;

use core::sync;

#[cfg(not(feature = "defmt"))]
use panic_halt as _;
#[cfg(feature = "defmt")]
use {defmt_rtt as _, panic_probe as _};

use embassy_executor::Spawner;
use embassy_executor::Executor;
use embassy_stm32::{gpio::{self, Level, Output, OutputType, Speed, Pull}, pac::spi, time::mhz, wdg::IndependentWatchdog};
use embassy_stm32::{Config, bind_interrupts, dma, pac, peripherals, rcc};
use embassy_stm32::peripherals::IWDG1;
use embassy_stm32::time::{hz, khz};
use embassy_stm32::Peri;
use embassy_stm32::gpio::{AfType, Flex};
use embassy_stm32::timer::{BkIn1, BkIn2, BreakInput, BreakInputPin};
use embassy_stm32::timer::complementary_pwm::{BreakInputPolarity, FilterValue, ComplementaryPwm, ComplementaryPwmPin, IdlePolarity, Ossi, Ossr};
use embassy_stm32::timer::simple_pwm::{PwmPin, SimplePwm};
use embassy_stm32::time::Hertz;
use embassy_stm32::timer::low_level::{CountingMode};
use embassy_time::Timer;
use fmt::{info, unwrap, warn};

use embassy_stm32::adc::{self, Adc, AdcChannel as _, BorrowedAdcChannel};
use embassy_stm32::timer::Channel;

use embassy_sync::blocking_mutex::{raw::NoopRawMutex, NoopMutex};
use embassy_embedded_hal::shared_bus::asynch::spi::{SpiDevice, SpiDeviceWithConfig};
use embassy_sync::mutex::Mutex;
use static_cell::StaticCell;
use embassy_stm32::mode::Async;
use embassy_stm32::spi::{Config as SpiConfig, Spi};

use libm;

use embassy_stm32::exti::{self, ExtiInput};
use embassy_executor::InterruptExecutor;
use embassy_stm32::interrupt;
use embassy_stm32::interrupt::{InterruptExt, Priority};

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
    EXTI2 => exti::InterruptHandler<embassy_stm32::interrupt::typelevel::EXTI2>;
    EXTI3 => exti::InterruptHandler<embassy_stm32::interrupt::typelevel::EXTI3>;
});

static SPI_BUS: StaticCell<gate_driver::SpiBus> = StaticCell::new(); //
static GATE_DRIVERS: StaticCell<[gate_driver::SharedGateDriver; 6]> = StaticCell::new();

static EXECUTOR_FOC: InterruptExecutor = InterruptExecutor::new();
static EXECUTOR_HIGH: InterruptExecutor = InterruptExecutor::new();

// UART4/UART5 are unused peripherals. Their interrupts are borrowed to run the
// high-priority executors and are only ever triggered from software.
#[interrupt]
unsafe fn UART4() {
    unsafe {
        EXECUTOR_FOC.on_interrupt();
    }
}

#[interrupt]
unsafe fn UART5() {
    unsafe {
        EXECUTOR_HIGH.on_interrupt();
    }
}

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
            source: PllSource::Hse,
            prediv: PllPreDiv::Div5,
            mul: PllMul::Mul160,
            divp: Some(PllDiv::Div2),
            divq: Some(PllDiv::Div4),
            divr: Some(PllDiv::Div8),
        });
        config.rcc.pll2 = Some(Pll {
            source: PllSource::Hse,
            prediv: PllPreDiv::Div5,
            mul: PllMul::Mul80,
            divp: Some(PllDiv::Div4),
            divq: Some(PllDiv::Div4),
            divr: Some(PllDiv::Div2),
        });

        config.rcc.sys = Sysclk::Pll1P; // 400 Mhz
        config.rcc.ahb_pre = AHBPrescaler::Div2; // 200 Mhz
        config.rcc.apb1_pre = APBPrescaler::Div2; // 100 Mhz
        config.rcc.apb2_pre = APBPrescaler::Div2; // 100 Mhz
        config.rcc.apb3_pre = APBPrescaler::Div2; // 100 Mhz
        config.rcc.apb4_pre = APBPrescaler::Div2; // 100 Mhz
        config.rcc.voltage_scale = VoltageScale::Scale1;
        config.rcc.mux.adcsel = mux::Adcsel::Pll2P;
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
    pwm.set_off_state_selection_idle(Ossi::IdleLevel);
    // Break input 2 requires both OSSI and OSSR to be set.
    pwm.set_off_state_selection_run(Ossr::IdleLevel);

    // The HAL's new() already set MOE, so turn the outputs off before enabling channels.
    pwm.set_master_output_enable(false);
    for ch in [Channel::Ch1, Channel::Ch2, Channel::Ch3] {
        pwm.enable(ch);
    }

    // nFLT1 and nFLT2 (active low) shut off the PWM in hardware through the break inputs.
    // They are also wired to PE2 and PE3, which the fault watcher uses.
    // Dropping these would disconnect the pins, so they must live as long as main.
    let _nflt1_break = break_pin::<BkIn1>(p.PE15);
    let _nflt2_break = break_pin::<BkIn2>(p.PA12);
    pwm.set_break_polarity(BreakInputPolarity::ActiveLow);
    pwm.set_break2_polarity(BreakInputPolarity::ActiveLow);
    pwm.set_break_filter(FilterValue::FckIntN8); // 8 timer clocks, 40 ns at 200 MHz
    pwm.set_break2_filter(FilterValue::FckIntN8);
    pwm.set_break_input_pin_enable(true);
    pwm.set_break2_input_pin_enable(true);
    pwm.set_automatic_output_enable(false); // only software may turn the PWM back on
    pwm.set_break_enable(true);
    pwm.set_break2_enable(true);
    foc::clear_break();

    // To set all outputs low in other circumstances
    // pwm.set_master_output_enable(false); // all six outputs low
    // pwm.set_master_output_enable(true);  // resume PWM

    // For just one phase
    // pwm.set_off_state_selection_run(Ossr::IdleLevel); // once, at setup
    // // Phase A: both low
    // pwm.set_duty(Channel::Ch1, 0);
    // pac::TIM1.ccer().modify(|w| w.set_ccne(0, false));

    // // Phase A: resume
    // pac::TIM1.ccer().modify(|w| w.set_ccne(0, true));
    let pwm_max_duty = pwm.get_max_duty() as u16;
    pwm.set_dead_time(pwm_max_duty/50); // 1% of max duty cycle, 50us * 1% = 500ns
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
    // PLL2_P is 100 MHz. Divide by 2 explicitly (the ADC halves it again, to 25 MHz): the default,
    // `Clock::Auto`, would run the ADC at 50 MHz and halve the sampling time.
    let mut adc_config = adc::Config::default();
    adc_config.clock = adc::Clock::Async(adc::Prescaler::Div2);
    let adc = Adc::new_blocking(p.ADC1, adc_config); // "blocking" only means no ADC interrupt; reads use DMA

    let dma = p.DMA1_CH1;
    // let mut vrefint = adc.enable_vrefint().degrade_adc();
    let cosine: BorrowedAdcChannel<peripherals::ADC1> = p.PA6.degrade_adc();
    let sine: BorrowedAdcChannel<peripherals::ADC1> = p.PB1.degrade_adc();
    let excitation: BorrowedAdcChannel<peripherals::ADC1> = p.PB0.degrade_adc();
    let vdc_adc: BorrowedAdcChannel<peripherals::ADC1>= p.PC0.degrade_adc();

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

    let mut debug_led = Output::new(p.PC2, Level::High, Speed::Low);

    // CH4 has no pin: it triggers the current sensing on TRGO2, early enough that the
    // measurement is centred on the counter reaching 0.
    let lead = currents.trigger_lead(rcc::frequency::<peripherals::TIM1>());
    pwm.set_duty(Channel::Ch4, lead);
    pwm.set_mms2(pac::timer::vals::Mms2::CompareOc4);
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
    let gate_drivers = GATE_DRIVERS.init([gate_driver1, gate_driver2, gate_driver3, gate_driver4, gate_driver5, gate_driver6].map(Mutex::new));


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

    // Set up nFLT pins for gate driver fault detection
    let nflt1 = ExtiInput::new(p.PE2, p.EXTI2, Pull::Up, Irqs);
    let nflt2 = ExtiInput::new(p.PE3, p.EXTI3, Pull::Up, Irqs);

    // Set up ASC pins
    let asc = Output::new(p.PE6, Level::Low, Speed::Low);
    let asc_en = Output::new(p.PE14, Level::Low, Speed::Low);

    // Set up ethernet
    let eth_resources = ethernet::EthernetResources {
        rng: p.RNG,
        eth: p.ETH,
        ref_clk: p.PA1,
        crs: p.PA7,
        rx_d0: p.PC4,
        rx_d1: p.PC5,
        tx_d0: p.PB12,
        tx_d1: p.PB13,
        tx_en: p.PB11,
        sma: p.ETH_SMA,
        mdio: p.PA2,
        mdc: p.PC1,
        phy_reset: p.PC3,
    };
    _spawner.spawn(ethernet_task(_spawner, eth_resources).unwrap());

    // Configure Watchdog
    // This should probably be the last thing we do
    let mut watchdog = IndependentWatchdog::new(p.IWDG1, 20_000_000);
    watchdog.unleash();
    _spawner.spawn(watchdog_task(watchdog).unwrap());
    info!("Independent watchdog configured!");

    // State Machine takes over
    interrupt::UART5.set_priority(Priority::P7);
    let high_spawner = EXECUTOR_HIGH.start(interrupt::UART5);
    high_spawner.spawn(state_machine_task().unwrap());

    _spawner.spawn(gd_fault_watcher(gate_drivers, nflt1, nflt2).unwrap());
    _spawner.spawn(gate_driver_spi_task(gate_drivers).unwrap());
    _spawner.spawn(can::can_inbox_task().unwrap());
    _spawner.spawn(can::can_telemetry_task().unwrap());

    interrupt::UART4.set_priority(Priority::P6);
    let foc_spawner = EXECUTOR_FOC.start(interrupt::UART4);
    foc_spawner.spawn(foc_task(Foc {
        pwm,
        currents,
        adc,
        dma,
        cosine,
        sine,
        excitation,
        vdc_adc,
        asc,
        asc_en
    }).unwrap());

    core::future::pending::<()>().await;
}

/// Connects a pin to a TIM1 break input, pulled up because nFLT is open drain.
fn break_pin<B: BreakInput>(pin: Peri<'static, impl BreakInputPin<peripherals::TIM1, B>>) -> Flex<'static> {
    let af = pin.af_num();
    let mut pin = Flex::new(pin);
    pin.set_as_af_unchecked(af, AfType::input(Pull::Up));
    pin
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
    tim1.cr2().modify(|w| w.set_mms(Mms::Enable));
    tim8.smcr().modify(|w| w.set_ts(Ts::Itr0));
    tim8.smcr().modify(|w| w.set_sms(Sms::TriggerMode));

    tim1.cr1().modify(|w| w.set_cen(true));
}

#[embassy_executor::task]
async fn watchdog_task(mut watchdog: IndependentWatchdog<'static, IWDG1>) {
    loop {
        Timer::after_secs(1).await;
        watchdog.pet();
    };
}