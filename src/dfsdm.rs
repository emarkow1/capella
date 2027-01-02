//! Minimal DFSDM1 driver: the inverter's three phase currents and its DC input
//! current, sampled together on TIM1_TRGO2.
//!
//! Phases A, B and C and the DC current arrive as 1-bit sigma-delta streams on
//! DATIN1, 2, 3 and 4, all clocked by CKOUT. Each has its own Sinc3 filter (FLT0, 1, 2
//! and 3), and the same hardware trigger starts all four.
//!
//! embassy-stm32 0.6 has the DFSDM1 interrupts and clock enable bits but no driver or
//! register definitions, so the few registers needed are defined here (see RM0468).

use core::future::poll_fn;
use core::marker::PhantomData;
use core::task::Poll;

use embassy_stm32::gpio::{AfType, Flex, OutputType, Pull, Speed};
use embassy_stm32::interrupt::typelevel::{self, Binding, Handler, Interrupt};
use embassy_stm32::peripherals::{PE10, PD3, PD6, PE4, PE7, RCC};
use embassy_stm32::time::Hertz;
use embassy_stm32::{Peri, pac, rcc};
use embassy_sync::waitqueue::AtomicWaker;

/// Filters in use; filter `n` converts channel `n + 1`.
const CHANNELS: usize = 4;

/// Largest oversampling ratio whose Sinc3 output (`fosr^3`) fits in 24 bits.
const MAX_FOSR: u32 = 203;

static WAKER: AtomicWaker = AtomicWaker::new();

mod regs {
    const BASE: usize = 0x4001_7800;

    pub const fn chcfgr1(ch: usize) -> *mut u32 {
        (BASE + 0x20 * ch) as *mut u32
    }
    pub const fn chcfgr2(ch: usize) -> *mut u32 {
        (BASE + 0x20 * ch + 0x04) as *mut u32
    }
    const fn flt(n: usize, offset: usize) -> *mut u32 {
        (BASE + 0x100 + 0x80 * n + offset) as *mut u32
    }
    pub const fn cr1(n: usize) -> *mut u32 {
        flt(n, 0x00)
    }
    pub const fn cr2(n: usize) -> *mut u32 {
        flt(n, 0x04)
    }
    pub const fn isr(n: usize) -> *mut u32 {
        flt(n, 0x08)
    }
    pub const fn icr(n: usize) -> *mut u32 {
        flt(n, 0x0c)
    }
    pub const fn jchgr(n: usize) -> *mut u32 {
        flt(n, 0x10)
    }
    pub const fn fcr(n: usize) -> *mut u32 {
        flt(n, 0x14)
    }
    pub const fn jdatar(n: usize) -> *mut u32 {
        flt(n, 0x18)
    }

    // CHCFGR1
    pub const SPICKSEL_CKOUT: u32 = 1 << 2;
    pub const CHEN: u32 = 1 << 7;
    pub const CKOUTDIV_SHIFT: u32 = 16; // channel 0 only
    pub const DFSDMEN: u32 = 1 << 31; // channel 0 only

    // FLTCR1
    pub const DFEN: u32 = 1 << 0;
    pub const JEXTSEL_TIM1_TRGO2: u32 = 1 << 8;
    pub const JEXTEN_RISING: u32 = 1 << 13;

    // FLTCR2 (enables), FLTISR (flags) and FLTICR (clear) share bit positions.
    pub const JEOC: u32 = 1 << 0; // cleared by reading JDATAR
    pub const JOVR: u32 = 1 << 2;

    // FLTFCR
    pub const FOSR_SHIFT: u32 = 16;
    pub const FORD_SINC3: u32 = 3 << 29;
}

fn read(reg: *mut u32) -> u32 {
    // SAFETY: only called with the DFSDM1 register addresses above.
    unsafe { reg.read_volatile() }
}

fn write(reg: *mut u32, value: u32) {
    // SAFETY: only called with the DFSDM1 register addresses above.
    unsafe { reg.write_volatile(value) }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum ConfigError {
    /// CKOUT must be nonzero, at most a quarter of the DFSDM clock, and
    /// reachable with a divider of 2 to 256.
    Clock,
    /// The oversampling ratio must be 2 to 203.
    Oversampling,
}

/// A conversion finished before the previous one was read. The stale samples
/// have been discarded, so the next read returns fresh ones.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Overrun;

pub struct InverterCurrents<'d> {
    // Owning the only pins this driver accepts also makes it the only instance.
    _pins: [Flex<'d>; 5],
    ckout: Hertz,
    fosr: u32,
}

impl<'d> InverterCurrents<'d> {
    /// Starts CKOUT and arms the filters. Conversions begin with the first
    /// TIM1_TRGO2 rising edge.
    ///
    /// CKOUT is `ckout` or the nearest achievable frequency below it. Data is
    /// sampled on its rising edge. A conversion takes `3 * fosr + 3` CKOUT cycles,
    /// which must be shorter than the trigger period.
    /// 
    /// AMC1304M25 input that would give an all-ones bitstream. Its linear range is ±250 mV.
    const MODULATOR_FULL_SCALE_V: f32 = 0.3125;
    const SHUNT_OHMS: f32 = 400e-6;

    /// Amps per count of a sample.
    pub fn amps_per_count(&self) -> f32 {
        Self::MODULATOR_FULL_SCALE_V / (Self::SHUNT_OHMS * self.full_scale() as f32)
    }
    pub fn new(
        rcc: &Peri<'_, RCC>,
        ckout_pin: Peri<'d, PD3>,
        phase_a: Peri<'d, PD6>,
        phase_b: Peri<'d, PE7>,
        phase_c: Peri<'d, PE4>,
        dc: Peri<'d, PE10>,
        _irqs: impl Binding<typelevel::DFSDM1_FLT0, InterruptHandler>
        + Binding<typelevel::DFSDM1_FLT1, InterruptHandler>
        + Binding<typelevel::DFSDM1_FLT2, InterruptHandler>
        + Binding<typelevel::DFSDM1_FLT3, InterruptHandler>,
        ckout: Hertz,
        fosr: u32,
    ) -> Result<Self, ConfigError> {
        if !(2..=MAX_FOSR).contains(&fosr) {
            return Err(ConfigError::Oversampling);
        }
        let Some(kernel) = rcc::clocks(rcc).pclk2.to_hertz() else {
            return Err(ConfigError::Clock);
        };
        if ckout.0 == 0 || ckout.0 > kernel.0 / 4 {
            return Err(ConfigError::Clock);
        }
        let divider = kernel.0.div_ceil(ckout.0);
        if divider > 256 {
            return Err(ConfigError::Clock);
        }

        enable_clock();

        // Alternate functions from the STM32H723VE datasheet.
        let input = AfType::input(Pull::None);
        let pins = [
            af(
                Flex::new(ckout_pin),
                3,
                AfType::output(OutputType::PushPull, Speed::VeryHigh),
            ),
            af(Flex::new(phase_a), 4, input),
            af(Flex::new(phase_b), 3, input),
            af(Flex::new(phase_c), 3, input),
            af(Flex::new(dc), 6, input),
        ];

        // The divider can only be changed while DFSDMEN is 0.
        let ckout_config = (divider - 1) << regs::CKOUTDIV_SHIFT;
        write(regs::chcfgr1(0), ckout_config);
        write(regs::chcfgr1(0), ckout_config | regs::DFSDMEN);

        for n in 0..CHANNELS {
            let ch = n + 1;
            // External serial data, rising edge, no offset, no right shift.
            write(regs::chcfgr2(ch), 0);
            write(regs::chcfgr1(ch), regs::SPICKSEL_CKOUT);
            write(regs::chcfgr1(ch), regs::SPICKSEL_CKOUT | regs::CHEN);

            // Filter and trigger settings can only be changed while DFEN is 0.
            let cr1 = regs::JEXTSEL_TIM1_TRGO2 | regs::JEXTEN_RISING;
            write(
                regs::fcr(n),
                regs::FORD_SINC3 | (fosr - 1) << regs::FOSR_SHIFT,
            );
            write(regs::jchgr(n), 1 << ch);
            write(regs::cr1(n), cr1);
            write(regs::cr1(n), cr1 | regs::DFEN);
        }

        // SAFETY: `_irqs` proves that our handler is bound to these vectors.
        unsafe {
            typelevel::DFSDM1_FLT0::enable();
            typelevel::DFSDM1_FLT1::enable();
            typelevel::DFSDM1_FLT2::enable();
            typelevel::DFSDM1_FLT3::enable();
        }

        Ok(Self {
            _pins: pins,
            ckout: Hertz(kernel.0 / divider),
            fosr,
        })
    }

    /// Waits for the next set of samples `[a, b, c, dc]`, each within
    /// `±full_scale()`. Waits forever if the trigger or CKOUT is not running.
    pub async fn read(&mut self) -> Result<[i32; CHANNELS], Overrun> {
        poll_fn(|cx| {
            WAKER.register(cx.waker());
            if let Some(result) = self.try_read() {
                return Poll::Ready(result);
            }
            for n in 0..CHANNELS {
                if read(regs::isr(n)) & regs::JEOC == 0 {
                    write(regs::cr2(n), regs::JEOC | regs::JOVR);
                }
            }
            // A filter may have finished between `try_read` and the loop above, in
            // which case its interrupt was left off. Check again so it isn't missed.
            match self.try_read() {
                Some(result) => Poll::Ready(result),
                None => Poll::Pending,
            }
        })
        .await
    }

    /// Returns the samples if all four channels have finished converting.
    pub fn try_read(&mut self) -> Option<Result<[i32; CHANNELS], Overrun>> {
        let mut ready = true;
        let mut overrun = false;
        for n in 0..CHANNELS {
            let isr = read(regs::isr(n));
            ready &= isr & regs::JEOC != 0;
            overrun |= isr & regs::JOVR != 0;
        }

        if overrun {
            // Drain every channel so the next set comes from a single trigger.
            for n in 0..CHANNELS {
                read(regs::jdatar(n));
                write(regs::icr(n), regs::JOVR);
            }
            return Some(Err(Overrun));
        }
        // The sample is the top 24 bits; an arithmetic shift sign-extends it.
        ready.then(|| Ok(core::array::from_fn(|n| read(regs::jdatar(n)) as i32 >> 8)))
    }

    /// Magnitude of a sample when the bitstream is all ones or all zeros.
    pub fn full_scale(&self) -> i32 {
        self.fosr.pow(3) as i32
    }

    /// Half a conversion, in ticks of a timer clocked at `timer_clock`. Trigger
    /// this long before an instant to centre the measurement on it.
    pub fn trigger_lead(&self, timer_clock: Hertz) -> u32 {
        let cycles = u64::from(3 * self.fosr + 3);
        (cycles * u64::from(timer_clock.0) / (2 * u64::from(self.ckout.0))) as u32
    }
}

impl Drop for InverterCurrents<'_> {
    fn drop(&mut self) {
        typelevel::DFSDM1_FLT0::disable();
        typelevel::DFSDM1_FLT1::disable();
        typelevel::DFSDM1_FLT2::disable();
        typelevel::DFSDM1_FLT3::disable();
        cortex_m::interrupt::free(|_| pac::RCC.apb2enr().modify(|w| w.set_dfsdm1en(false)));
    }
}

/// Clocks DFSDM1 from PCLK2 and resets it.
fn enable_clock() {
    // embassy-stm32 also modifies these registers, from any context.
    cortex_m::interrupt::free(|_| {
        pac::RCC
            .d2ccip1r()
            .modify(|w| w.set_dfsdm1sel(pac::rcc::vals::Dfsdmsel::Pclk2));
        pac::RCC.apb2enr().modify(|w| w.set_dfsdm1en(true));
        // Reading back ensures the clock is running before the first access.
        pac::RCC.apb2enr().read();
        pac::RCC.apb2rstr().modify(|w| w.set_dfsdm1rst(true));
        pac::RCC.apb2rstr().modify(|w| w.set_dfsdm1rst(false));
    });
}

fn af<'d>(mut pin: Flex<'d>, number: u8, kind: AfType) -> Flex<'d> {
    pin.set_as_af_unchecked(number, kind);
    pin
}

/// Bind this to `DFSDM1_FLT0`, `DFSDM1_FLT1`, `DFSDM1_FLT2` and `DFSDM1_FLT3`.
pub struct InterruptHandler {
    _private: PhantomData<()>,
}

macro_rules! impl_handler {
    ($($irq:ident => $n:literal),* $(,)?) => {$(
        impl Handler<typelevel::$irq> for InterruptHandler {
            unsafe fn on_interrupt() {
                // Mask rather than clear: `try_read` still needs the flags.
                write(regs::cr2($n), 0);
                WAKER.wake();
            }
        }
    )*};
}

impl_handler!(
    DFSDM1_FLT0 => 0,
    DFSDM1_FLT1 => 1,
    DFSDM1_FLT2 => 2,
    DFSDM1_FLT3 => 3,
);
