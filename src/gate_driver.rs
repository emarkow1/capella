use core::sync::atomic::AtomicBool;

use cortex_m::interrupt;
use embassy_stm32::{exti::ExtiInput, gpio::Output, mode::Async, spi::{mode::Master, Spi}};
use embassy_sync::{blocking_mutex::raw::NoopRawMutex, mutex::Mutex};
use embassy_embedded_hal::shared_bus::asynch::spi::{SpiDevice, SpiDeviceWithConfig};
use embedded_hal_async::spi::SpiDevice as _;
use defmt::*;
use libm::logf;
use embassy_time::Timer;
use self::panic;
use embassy_stm32::peripherals::{PE2, PE3};

use crate::foc::clear_break;
use crate::statemachine::*;
use embassy_futures::select::select;

pub type SpiBus = Mutex<NoopRawMutex, Spi<'static, Async, Master>>;
pub type GateDriver = SpiDevice<'static, NoopRawMutex, Spi<'static, Async, Master>, Output<'static>>;
// Shared between the SPI task and the fault watcher. Hold the lock for a whole register access,
// since a read spans two SPI transactions.
pub type SharedGateDriver = Mutex<NoopRawMutex, GateDriver>;

pub static GD_FAULTED: AtomicBool = AtomicBool::new(false);


// UCC5870 max SPI frequency: 4 MHz
// All devices respond to CA = 0x0 or 0xF when configured in independent slave mode

const GD_ADC_SCALE:f32 = 3.519e-3;
const PHASE_VOLTAGE_SCALE:f32 =  201.02;

#[repr(u16)]
enum GDMsgType {
    DrvEn =     0xF009,     // Driver output enable
    DrvDis =    0xF00A,     // Driver output disable
    RDData =    0xF100,     // Read data from register address RA[4:0]
    CfgIn =     0xF222,     // Enter configuration state
    Nop =       0xF542,     // No operation
    SwReset =   0xF708,     // Software reset (reinitialize the configurable registers)
    Wrh =       0xFA00,     // Write D[15:8] to register RA[4:0]
    Wrl =       0xFB00,     // Write D[7:0] to register RA[4:0]
    Wra =       0xFC00,     // Write register address RA[4:0]
    WrCa =      0xFDA0,     // Write chip address CA[3:0]
}

// Register addresses
const CFG1: u8 = 0x0; // Configuration register 1: Primary side device configuration. VCC1 UVLO and OVLO, IO deglitch timer, Over temperature, nFLT2 pin function, and dead time setting.
const CFG2: u8 = 0x1; // Configuration register 2: nFLT1,2 pin function setting.
const CFG3: u8 = 0x2; // Configuration register 3: Gate driver output fault reaction setting
const CFG4: u8 = 0x3; // Configuration register 4: Protection and monitoring function setting. Enabling or disabling of the functions.
const CFG5: u8 = 0x4; // Configuration register 5: Protection and monitoring function setting. Enabling or disabling of the functions. Threshold setting.
const CFG6: u8 = 0x5; // Configuration Registers 6: Protection and monitoring function setting. Enabling or disabling of the functions. Threshold and timer setting.
const CFG7: u8 = 0x6; // Configuration Registers 7: Protection and monitoring function setting. Enabling or disabling of the functions. Threshold and timer setting.
const CFG8: u8 = 0x7; // Configuration register 8: Protection and monitoring function setting. Enabling or disabling of the functions. Threshold and timer setting.
const CFG9: u8 = 0x8; // Configuration register 9: nFLT1,2 pin function setting.
const CFG10: u8 = 0x9; // Configuration register 10: Gate driver output fault reaction setting.
const CFG11: u8 = 0xA; // Configuration register 11: Gate driver output fault reaction setting
const ADCDATA1: u8 = 0xB; // ADC data register 1: Digital representation of sampled AI1 voltage
const ADCDATA2: u8 = 0xC; // ADC data register 2: Digital representation of sampled AI2 voltage
const ADCDATA3: u8 = 0xD; // ADC data register 3: Digital representation of sampled AI3 voltage
const ADCDATA4: u8 = 0xE; // ADC data register 4: Digital representation of sampled AI4 voltage
const ADCDATA5: u8 = 0xF; // ADC data register 5: Digital representation of sampled AI5 voltage
const ADCDATA6: u8 = 0x10; // ADC data register 6: Digital representation of sampled AI6 voltage
const ADCDATA7: u8 = 0x11; // ADC data register 7: Digital representation of sampled internal die temperature
const ADCDATA8: u8 = 0x12; // ADC data register 8: Digital representation of sampled divided OUTH voltage for VGTH monitor
const CRCDATA: u8 = 0x13; // SPI CRC Data Register
const SPITEST: u8 = 0x14; // SPI read/write test Register
const GDADDRESS: u8 = 0x15; // Driver address register
const STATUS1: u8 = 0x16; // Status register 1: Fault status.
const STATUS2: u8 = 0x17; // Status register 2: Fault and pin status. 
const STATUS3: u8 = 0x18; // Status register 3: Fault status.
const STATUS4: u8 = 0x19; // Status register 4: Fault status.
const STATUS5: u8 = 0x1A; // Status register 5: Fault status.
const CONTROL1: u8 = 0x1B; // Control register 1: Diagnostic commands.
const CONTROL2: u8 = 0x1C; // Control register 2: Diagnostic commands.
const ADCCFG: u8 = 0x1D; // ADC setting
const DOUTCFG: u8 = 0x1E; // DOUT function setting


#[embassy_executor::task]
pub async fn gate_driver_spi_task(gds: &'static [SharedGateDriver; 6]) -> ! {
    // First configure gate drivers
    if !configure_gate_drivers(gds).await {
        error!("Failed to configure gate drivers");
    }

    // next, do continuous reads
    loop {
        // Read phase voltages and transistor temperatures
        // Low side gate drivers (GD2, GD4, GD6) measure the phase voltages
        // All gate drivers measure the transistor temperatures
        for (num, gd) in gds.iter().enumerate() {
            let transistor_temp = read_transistor_temperature(&mut *gd.lock().await).await;
            if num % 2 == 1 {
                let phase_voltage = read_phase_voltage(&mut *gd.lock().await).await;
                info!("GD{}: Phase voltage: {} V, Transistor temperature: {} C", num + 1, phase_voltage, transistor_temp);
            } else {
                info!("GD{}: Transistor temperature: {} C", num + 1, transistor_temp);
            }
        }
        Timer::after_millis(100).await; // adjust timing as necessary
    }
}

// This task MUST spawn before the state machine and gd_spi_task, otherwise a fault on boot would not be detected
#[embassy_executor::task]
pub async fn gd_fault_watcher(gds: &'static [SharedGateDriver; 6], mut nflt1: ExtiInput<'static, Async>, mut nflt2: ExtiInput<'static, Async>) -> ! {
    loop {
        select(nflt1.wait_for_low(), nflt2.wait_for_low()).await;
        // The TIM1 break inputs have already shut off the PWM in hardware. This keeps it off and tells the state machine.
        // The gate drivers can be disabled over SPI, but this will take longer
        GD_FAULTED.store(true, core::sync::atomic::Ordering::Relaxed);
        EVENT_QUEUE.send(EventframeState::SelfFault).await;
        for gd in gds.iter() {
            disable_gate_driver(&mut *gd.lock().await).await;
        }

        // Once gate drives are disabled, read the status registers and figure out which driver failed and why
        let mut statuses = [[0u16; 5]; 6];
        for (i, gd) in gds.iter().enumerate() {
            statuses[i] = read_status_registers(&mut *gd.lock().await).await;
            // TODO: parse statuses and log faults over CAN
        }
        // Wait on the level, since the pins may have gone high during the SPI traffic above
        while nflt1.is_low() || nflt2.is_low() {
            nflt1.wait_for_high().await;
            nflt2.wait_for_high().await;
        }
        clear_break();
        GD_FAULTED.store(false, core::sync::atomic::Ordering::Relaxed);
        EVENT_QUEUE.send(EventframeState::SelfFaultCleared).await;
        for gd in gds.iter() {
            enable_gate_driver(&mut *gd.lock().await).await;
        }
    }
}

// There's definitely a way to read a queue of commands, leveraging the fact that the gate driver will respond to the next command with the previous command's response. 
// Perhaps I'll leave that to a new firmware lead or member

async fn read_reg(gd: &mut GateDriver, reg_addr: u8) -> u16 {
    // RDData command:  CA[3:0], 0001000, RA[4:0]
    // Nop command:     CA[3:0], 010101000010
    // In order to read from the UCC5870, we need to send a RDData command, which has no concurrent response.
    // The response is sent concurrently with the next command, the easiest way to do this is to follow up with a Nop
    let cmd = GDMsgType::RDData as u16 | (reg_addr & 0x1F) as u16;
    let nop = GDMsgType::Nop as u16;
    let mut rx = [0u8; 2];

    gd.write(&cmd.to_be_bytes()).await.unwrap();
    gd.transfer(&mut rx, &nop.to_be_bytes()).await.unwrap();

    u16::from_be_bytes(rx)
}

async fn write_reg(gd: &mut GateDriver, reg_addr: u8, data: u16) -> bool {
    let addr_cmd = GDMsgType::Wra as u16 | (reg_addr & 0x1F) as u16;
    let low_data_cmd = GDMsgType::Wrl as u16 | (data & 0xFF);
    let high_data_cmd = GDMsgType::Wrh as u16 | (data >> 8);

    gd.write(&addr_cmd.to_be_bytes()).await.unwrap();
    gd.write(&low_data_cmd.to_be_bytes()).await.unwrap();
    gd.write(&high_data_cmd.to_be_bytes()).await.unwrap();

    read_reg(gd, reg_addr).await == (data)
}

// ADCDATAx registers
// bits [15:10] -> timestamp
// bits [9:0] -> data
// ADC volts = data * 3.519mV
async fn read_phase_voltage(gd: &mut GateDriver) -> f32 {
    let raw = read_reg(gd, ADCDATA1).await & 0x03FF;
    raw as f32 * GD_ADC_SCALE * PHASE_VOLTAGE_SCALE
}

async fn read_transistor_temperature(gd: &mut GateDriver) -> f32 {
    // Thermistor NCU18XH103F60RB
    // AI1, AI3, and AI5 can output a bias current, meaning there is no need for a voltage divider.
    // default output is 0.3mA, max ADC voltage is 3.6V, corrosponds to 12kOhm -> ~20C
    let raw = read_reg(gd, ADCDATA3).await & 0x03FF;
    let v_therm = raw as f32 * GD_ADC_SCALE;
    let r = v_therm / 0.3e-3;
    let temp = 1.0 / (1.0 / 298.15 + logf(r/10e3)/3380.0) - 273.15;
    temp
}

async fn enable_gate_driver(gd: &mut GateDriver) {
    let cmd = GDMsgType::DrvEn as u16;
    gd.write(&cmd.to_be_bytes()).await.unwrap();
}

async fn disable_gate_driver(gd: &mut GateDriver) {
    let cmd = GDMsgType::DrvDis as u16;
    gd.write(&cmd.to_be_bytes()).await.unwrap();
}

async fn read_status_registers(gd: &mut GateDriver) -> [u16; 5] {
    let mut status = [0u16; 5];
    for (i, reg_addr) in (STATUS1..=STATUS5).enumerate() {
        status[i] = read_reg(gd, reg_addr).await;
    }
    status
}

async fn configure_gate_drivers(gds: &[SharedGateDriver; 6]) -> bool {
    if GD_FAULTED.load(core::sync::atomic::Ordering::Relaxed) {
        error!("Gate driver fault detected, cannot configure gate drivers");
        return false;
    }
    // CFG1 Register - Table 7-6
    // UVLO Enabled, 3.3V Logic rail
    let uv1_dis:u16 = 0x0;
    let uvlo1_level: u16 = 0x0;
    let ovlo1_level: u16 = 0x0;
    let io_deglitch: u16 = 0x1; // 70ns filter
    let gd_twn_pri_dis: u16 = 0x0; // Over temperature warning of gate driver VCC1 side enable:
    let cfg1_reserved9: u16 = 0x0;
    let ov1_dis: u16 = 0x0;
    let cfg1_reserved7: u16 = 0x0;
    let nflt_dout_mux: u16 = 0x0; // nFLT2 enabled
    let tdead: u16 = 0x1; // dead time = tdead (decimal) * 70ns + 105ns

    let cfg1_cmd = (uv1_dis << 15) | (uvlo1_level << 14) | (ovlo1_level << 13) | (io_deglitch << 11) | (gd_twn_pri_dis << 10) | (cfg1_reserved9 << 9) | (ov1_dis << 8) | (cfg1_reserved7 << 7) | (nflt_dout_mux << 6) | tdead;

    // CFG2 Register - Table 7-7
    let int_comm_pri_fault_p: u16 = 0x1; // report inter-die communication failure to nFLT1
    let ovlo1_fault_p: u16 = 0x0; // report VCC1 OVLO to nFLT1
    let uvlo1_fault_p: u16 = 0x0; // report VCC1 UVLO to nFLT1
    let stp_fault_p: u16 = 0x0; // report STP fault to nFLT1
    let clk_mon_pri_fault: u16 = 0x0; // report clock monitor failure to nFLT1
    let spi_fault_p: u16 = 0x1; // report SPI failure to nFLT2
    let cfg_crc_fault_p: u16 = 0x0; // report CRC failure to nFLT2
    let int_reg_pri_fault_p: u16 = 0x0; // report internal register failure to nFLT1
    let trim_crc_pri_fault_p: u16 = 0x0; // report trim CRC failure to nFLT*
    let bist_pri_fault_p: u16 = 0x0; // report BIST failure to nFLT*
    let cfg2_reserved4: u16 = 0x0;
    let cfg_reserved3: u16 = 0x0;
    let gd_twn_pri_fault_p: u16 = 0x0; // report over temperature warning to nFLT*
    let vreg1_ilim_fault_p: u16 = 0x0; // report VREG1 ILIM to nFLT1
    let pwm_check_fault_p: u16 = 0x0; // report PWM check failure to nFLT1

    let cfg2_cmd = (int_comm_pri_fault_p << 15) | (ovlo1_fault_p << 14) | (uvlo1_fault_p << 13) | (stp_fault_p << 12) | (clk_mon_pri_fault << 11) | (spi_fault_p << 9) | (cfg_crc_fault_p << 8) | (int_reg_pri_fault_p << 7) | (trim_crc_pri_fault_p << 6) | (bist_pri_fault_p << 5) | (cfg2_reserved4 << 4) | (cfg_reserved3 << 3) | (gd_twn_pri_fault_p << 2) | (vreg1_ilim_fault_p << 1) | (pwm_check_fault_p);

    // CFG3 Register - Table 7-8
    let fs_state_uvlo1_fault: u16 = 0x0; // OUTH/OUTL outputs pulled low during unmasked VCC1 UVLO fault
    let fs_state_ovlo1_fault: u16 = 0x0; // OUTH/OUTL outputs pulled low during unmasked VCC1 OVLO fault
    let fs_state_pwm_chk: u16 = 0x0; // OUTH/OUTL outputs pulled low during unmasked PWM check fault
    let fs_state_stp_fault: u16 = 0x0; // OUTH/OUTL outputs pulled low during unmasked shoot-through fault (covers bits 12-11)
    let cfg3_reserved10: u16 = 0x0;
    let fs_state_spi_fault: u16 = 0x2; // OUTH/OUTL outputs no action during unmasked SPI fault (covers bits 9-8)
    let fs_state_int_reg_pri_fault: u16 = 0x0; // OUTH/OUTL outputs pulled low during unmasked internal register fault
    let fs_state_int_comm_pri_fault: u16 = 0x0; // OUTH/OUTL outputs pulled low during unmasked inter-die communication fault
    let ito1_en: u16 = 0x1; // Current source output at AI1, AI3, AI5 enabled
    let ito2_en: u16 = 0x0; // Current source output at AI2, AI4, AI6 disabled
    let fs_state_cfg_crc_pri_fault: u16 = 0x0; // OUTH/OUTL outputs pulled low in the case of configuration register CRC fault
    let ai_iztc_sel: u16 = 0x2; // AI3 bias current on (covers bits 2-0)

    let cfg3_cmd = (fs_state_uvlo1_fault << 15) | (fs_state_ovlo1_fault << 14) | (fs_state_pwm_chk << 13) | (fs_state_stp_fault << 11) | (cfg3_reserved10 << 10) | (fs_state_spi_fault << 8) | (fs_state_int_reg_pri_fault << 7) | (fs_state_int_comm_pri_fault << 6) | (ito1_en << 5) | (ito2_en << 4) | (fs_state_cfg_crc_pri_fault << 3) | (ai_iztc_sel << 0);

    // CFG4 Register - Table 7-9
    let uv2_dis: u16 = 0x0; // VCC2 UVLO enabled
    let ps_tsd_deglitch: u16 = 0x0; // 250ns power switch thermal shutdown deglitch filter time (covers bits 14-13)
    let desat_deglitch: u16 = 0x0; //158ns desaturation glitch timer
    let ov2_dis: u16 = 0x0; // VCC2 OVLO enabled
    let mclp_cfg: u16 = 0x0; // internal miller clamp
    let gm_blk: u16 = 0x1; // 1000ns gate voltage monitor blanking time (covers bits 9-8)
    let gm_dis: u16 = 0x0; // gate voltage monitor enabled
    let mclp_dis: u16 = 0x0; // miller clamp enabled
    let vceclp_en: u16 = 0x0; // VCE clamp disabled
    let desat_en: u16 = 0x1; // desaturation detection enabled
    let scp_dis: u16 = 0x0; // short circuit protection enabled
    let ocp_dis: u16 = 0x0; // overcurrent protection enabled
    let ps_tsd_en: u16 = 0x1; // power switch thermal shutdown enabled
    let uvov3_en: u16 = 0x0; // VEE2 UVLO and OVLO function disabled

    let cfg4_cmd = (uv2_dis << 15) | (ps_tsd_deglitch << 13) | (desat_deglitch << 12) | (ov2_dis << 11) | (mclp_cfg << 10) | (gm_blk << 8) | (gm_dis << 7) | (mclp_dis << 6) | (vceclp_en << 5) | (desat_en << 4) | (scp_dis << 3) | (ocp_dis << 2) | (ps_tsd_en << 1) | (uvov3_en);

    // CFG5 Register - Table 7-10
    let gm_sto2lto_dis: u16 = 0x0; // gate monitor enabled during sto or 2ltoff
    let desatth: u16 = 0xE; // V_desat = 2.5V + 500mV * desatth (covers bits 14-11)
    let desat_chg_curr: u16 = 0x3; // Blanking cap charging current = 1mA (covers bits 10-9)
    let desat_dchg_en: u16 = 0x1; // Desat input pull down current enabled
    let mclpth: u16 = 0x1; // Active miller clamp threshold voltage = 2V (covers bits 7-6)
    let sto_curr: u16 = 0x2; // Soft turn-off current = 0.3A (covers bits 5-4)
    let ltoff_sto_en: u16 = 0x0; // STO/2LTOFF is disabled (covers bits 3-1)
    let pwm_mute_en: u16 = 0x1; // PWM is muted for t_mute in case of SC/OC/OT faults

    let cfg5_cmd = (gm_sto2lto_dis << 15) | (desatth << 11) | (desat_chg_curr << 9) | (desat_dchg_en << 8) | (mclpth << 6) | (sto_curr << 4) | (ltoff_sto_en << 1) | (pwm_mute_en);
    
    // CFG6 Register - Table 7-11
    let octh: u16 = 0x0; // overcurrent detection threshold = 200mV (covers bits 15-12)
    let scth: u16 = 0x2; // short circuit fault detection threshold = 1000mV (covers bits 11-10)
    let temp_curr: u16 = 0x1; // constant current source for temp sensing diodes = 0.3mA (covers bits 9-8)
    let sc_blk: u16 = 0x0; // short circuit fault blanking time = 100ns (covers bits 7-6)
    let oc_blk: u16 = 0x0; // overcurrent fault blanking time = 500ns (covers bits 5-3)
    let ps_tsdth: u16 = 0x2; // power switch thermal shutdown threshold = 1.5V (covers bits 2-0)

    let cfg6_cmd = (octh << 12) | (scth << 10) | (temp_curr << 8) | (sc_blk << 6) | (oc_blk << 3) | (ps_tsdth);

    // CFG7 Register - Table 7-12
    // Our VCC2 is 15V and VEE2 is -3V
    let uvlo2th: u16 = 0x2; // VCC2 UVLO threshold 12V (turn on), 11V (turn off) (covers bits 15-14)
    let ovlo2th: u16 = 0x2; // VCC2 ovlo threshild 19V (turn on), 20V (turn off) (covers bits 13-12)
    let uvlo3th: u16 = 0x0; // VEE2 UVLO threshold -3V (turn on), -2V (turn off) (covers bits 11-10)
    let ovlo3th: u16 = 0x0; // VEE2 OVLO threshold -1V (turn on), 0V (turn off) (covers bits 9-8)
    let adc_en: u16 = 0x1; // ADC sampling enabled
    let adc_samp_mode: u16 = 0x0; // ADC sampling mode = center aligned (covers bits 6-5)
    let adc_samp_dly: u16 = 0x2; // ADC sampling point minimum delay setting with reference to pwm rising edge = 840ns (covers bits 4-3)
    let adc_fault_p: u16 = 0x0; // ADC fault reporting to nFLT1 disabled
    let fs_state_adc_fault: u16 = 0x0; // OUTH/OUTL outputs pulled low during unmasked ADC fault (covers bits 1-0)

    let cfg7_cmd = (uvlo2th << 14) | (ovlo2th << 12) | (uvlo3th << 10) | (ovlo3th << 8) | (adc_en << 7) | (adc_samp_mode << 5) | (adc_samp_dly << 3) | (adc_fault_p << 2) | (fs_state_adc_fault);
    
    // CFG8 Register - Table 7-13
    let gd_2loff_volt: u16 = 0x0; // Plateau voltage during two-level turnoff = 6V (covers bits 15-13)
    let gd_2loff_time: u16 = 0x0; // Duration of plateau voltage during two-level turnoff = 150ns (covers bits 12-10)
    let gd_2loff_curr: u16 = 0x0; // Gate discharge current for transition to plateau voltage level = 0.3A (covers bits 9-8)
    let cfg8_reserved7: u16 = 0x0;
    let crc_dis: u16 = 0x0; // Configuration crc check enabled
    let gd_2loff_sto_en: u16 = 0x1; // STO is enabled for the transition from mid voltage level
    let vref_sel: u16 = 0x1; // External VREF voltage
    let ai_asc_mux: u16 = 0x1; // AI5 and AI6 are configured as ADC inputs. The secondary side ASC function is disabled
    let iout_sel: u16 = 0x0; // Gate drive strength selection. IOUT_SEL may be changed while in active mode, however the crc check must first be disabled by setting CRC_DIS=1 to avoid a configuration CRC fault
    // Gate drive output stage all elements enabled (covers bits 2-0)

    let cfg8_cmd = (gd_2loff_volt << 13) | (gd_2loff_time << 10) | (gd_2loff_curr << 8) | (cfg8_reserved7 << 7) | (crc_dis << 6) | (gd_2loff_sto_en << 5) | (vref_sel << 4) | (ai_asc_mux << 3) | (iout_sel);

    // CFG9 Register - Table 7-14
    let spare: u16 = 0x1; // No effect on driver functionality.
    let sc_fault_p: u16 = 0x0; // Report SC fault to nfLT1
    let oc_fault_p: u16 = 0x0; // Report OC fault to nFLT1
    let gm_fault_p: u16 = 0x0; // Report gate voltage monitor fault to nFLT1 (covers bits 12-11)
    let uvlo23_fault_p: u16 = 0x0; // Report VCC2 and VEE2 UVLO faults to nFLT1
    let ovlo23_fault_p: u16 = 0x0; // Report VCC2 and VEE2 OVLO faults to nFLT1
    let ps_tsd_fault_p: u16 = 0x1; // Report power switch thermal shutdown fault to nFLT1
    let gd_tsd_sec_fault_p: u16 = 0x0; // Report gate driver thermal shutdown fault to nFLT1 (The thermal shutdown shuts down the secondary side, regardless of the state of this bit)
    let int_comm_sec_fault_p: u16 = 0x1; // Report inter-die communication failure to nFLT1
    let cfg_crc_sec_fault_p: u16 = 0x0; // Report configuration register CRC failure to nFLT1
    let trim_crc_sec_fault_p: u16 = 0x0; // Report trim CRC failure to nFLT*
    let int_reg_sec_fault_p: u16 = 0x0; // Report internal register failure to nFLT1
    let bist_sec_fault_p: u16 = 0x0; // Report BIST failure to nFLT1 and 2
    let vreg2_ilimit_fault_p: u16 = 0x0; // Report VREG2 ILIMIT fault to nFLT1
    let clk_mon_sec_fault_p: u16 = 0x0; // Report clock monitor failure to nFLT1

    let cfg9_cmd = (spare << 15) | (sc_fault_p << 14) | (oc_fault_p << 13) | (gm_fault_p << 11) | (uvlo23_fault_p << 10) | (ovlo23_fault_p << 9) | (ps_tsd_fault_p << 8) | (gd_tsd_sec_fault_p << 7) | (int_comm_sec_fault_p << 6) | (cfg_crc_sec_fault_p << 5) | (trim_crc_sec_fault_p << 4) | (int_reg_sec_fault_p << 3) | (bist_sec_fault_p << 2) | (vreg2_ilimit_fault_p << 1) | (clk_mon_sec_fault_p);
    
    // CFG10 Register - Table 7-15
    let gd_twn_sec_en: u16 = 0x1; // Over temperature warning of gate driver VCC2 side enable
    let spare2: u16 = 0x1; // No effect on driver functionality.
    let fs_state_desat_scp: u16 = 0x0; // OUTH/OUTL pulled low during DESAT/SCP fault (covers bits 13-12)
    let fs_state_int_reg_fault: u16 = 0x0; // OUTH/OUTL pulled low during internal register fault
    let cfg10_reserved10: u16 = 0x0;
    let fs_state_ocp: u16 = 0x0; // OUTH/OUTL pulled low during overcurrent fault
    let fs_state_ps_tsd: u16 = 0x0; // OUTH/OUTL pulled low during power switch thermal shutdown fault
    let spare3: u16 = 0x0; // No effect on driver functionality. (covers bits 5-4)
    let fs_state_gm = 0x2; // OUTH/OUTL Hi-Z during gate voltage monitor fault (covers bits 3-2)
    let fs_state_int_com_sec: u16 = 0x0; // OUTH/OUTL pulled low during inter-die communication fault (covers bits 1-0)

    let cfg10_cmd = (gd_twn_sec_en << 15) | (spare2 << 14) | (fs_state_desat_scp << 12) | (fs_state_int_reg_fault << 11) | (cfg10_reserved10 << 10) | (fs_state_ocp << 8) | (fs_state_ps_tsd << 6) | (spare3 << 4) | (fs_state_gm << 2) | (fs_state_int_com_sec);

    // CFG11 Register - Table 7-16
    let fs_state_uvlo2: u16 = 0x0; // OUTH/OUTL pulled low during VCC2 UVLO fault (covers bits 15-14)
    let fs_state_ovlo2: u16 = 0x0; // OUTH/OUTL pulled low during VCC2 OVLO fault (covers bits 13-12)
    let fs_state_uvlo3: u16 = 0x0; // OUTH/OUTL pulled low during VEE2 UVLO fault (covers bits 11-10)
    let fs_state_ovlo3: u16 = 0x0; // OUTH/OUTL pulled low during VEE2 OVLO fault (covers bits 9-8)
    let fs_state_trim_crc_sec_fault: u16 = 0x0; // OUTH/OUTL pulled low during trim CRC failure (covers bits 7-6)
    let fs_state_cfg_crc_sec_fault: u16 = 0x0; // OUTH/OUTL pulled low during configuration register CRC fault (covers bits 5-4)
    let vce_clmp_hld_time: u16 = 0x0; // VCE clamp hold time = 100ns (covers bits 3-2)
    let fs_state_clk_mon_sec_fault: u16 = 0x0; // OUTH/OUTL pulled low during clock monitor failure (covers bits 1-0)

    let cfg11_cmd = (fs_state_uvlo2 << 14) | (fs_state_ovlo2 << 12) | (fs_state_uvlo3 << 10) | (fs_state_ovlo3 << 8) | (fs_state_trim_crc_sec_fault << 6) | (fs_state_cfg_crc_sec_fault << 4) | (vce_clmp_hld_time << 2) | (fs_state_clk_mon_sec_fault);

    let cfg_init_cmd = GDMsgType::CfgIn as u16;

    // Write configuration registers to all gate drivers
    let mut success = [true; 6];
    for (i, gd) in gds.iter().enumerate() {
        let gd = &mut *gd.lock().await;
        gd.write(&cfg_init_cmd.to_be_bytes()).await.unwrap();
        success[i] &= write_reg(gd, CFG1, cfg1_cmd).await;
        success[i] &= write_reg(gd, CFG2, cfg2_cmd).await;
        success[i] &= write_reg(gd, CFG3, cfg3_cmd).await;
        success[i] &= write_reg(gd, CFG4, cfg4_cmd).await;
        success[i] &= write_reg(gd, CFG5, cfg5_cmd).await;
        success[i] &= write_reg(gd, CFG6, cfg6_cmd).await;
        success[i] &= write_reg(gd, CFG7, cfg7_cmd).await;
        success[i] &= write_reg(gd, CFG8, cfg8_cmd).await;
        success[i] &= write_reg(gd, CFG9, cfg9_cmd).await;
        success[i] &= write_reg(gd, CFG10, cfg10_cmd).await;
        success[i] &= write_reg(gd, CFG11, cfg11_cmd).await;
        if !success[i] {
            error!("GD{} configuration failed", i + 1);
        }
    }

    if !success.iter().all(|&ok| ok) {
        return false;
    }
    for gd in gds.iter() {
        enable_gate_driver(&mut *gd.lock().await).await;
    }
    true
}