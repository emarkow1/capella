# Testing TODO

What needs to be done before each stage of testing. The list comes from reading the code, building it, and checking the gate driver settings against the UCC5870-Q1 datasheet (SLUSD86C). Nothing here has been confirmed on hardware yet. Line numbers are as of commit `d2944aa`.

## Values to confirm

- [x] ADC reference voltage (VREF+), assumed to be 3.3 V
- [x] DC bus divider ratio, assumed to be 201.02 (the gate driver phase voltage ratio)
- [x] Dead time, 500 ns according to the comment in `main.rs`

## Before the first flash

- [x] **Install `probe-rs`.** `cargo run` uses it as the runner.
- [x] **Turn on the FPU.** Change the target from `thumbv7em-none-eabi` to `thumbv7em-none-eabihf` in [.cargo/config.toml](../.cargo/config.toml) and [rust-toolchain.toml](../rust-toolchain.toml). All float math currently runs in software, so the FOC loop may miss its 50 µs deadline.
- [x] **Log current-sample overruns.** A missed deadline turns the PWM off silently ([foc.rs:80](../src/foc.rs#L80)). Add a counter.
- [ ] **Measure the FOC loop time.** It must stay under 50 µs at 20 kHz.

## Before enabling the power stage

- [x] **Handle drive disable.** `drive_enable = 0` is ignored ([can.rs:77](../src/can.rs#L77)). The PWM only stops on a fault or once current commands are 1 s old.
- [x] **Fix the dead time.** [main.rs:192](../src/main.rs#L192) gives about 250 ns, not 500 ns. In center-aligned mode, max duty is half the PWM period.
- [x] **Report gate monitor faults.** `gm_fault_p = 0` masks the fault ([gate_driver.rs:493](../src/gate_driver.rs#L493)). Set it to `1` to report it on nFLT1.
- [x] **Fix the bus voltage scaling.** `VDC_PER_COUNT` leaves out the ADC reference voltage ([foc.rs:38](../src/foc.rs#L38)). With the assumed values above, the bus voltage reads 3.3x low and the loop gain is 3.3x too high.
- [x] **Reject a bad bus voltage.** Keep the PWM off when it is too low or out of range. Near 0 V, the duty can become NaN and convert to 0, which turns on all three low-side switches.
- [x] **Enforce the current limits.** DCL and CCL are received over CAN but never used.
- [x] **Add a software overcurrent trip.** When the current exceeds the limit, the system should shut down.
- [x] **Drive `ASC` (PE6) and `ASC_EN` (PE14) low at boot.** They are in the pinout but never configured. The gate drivers have internal pulldowns, so this is a precaution.

## Before spinning a motor

- [ ] **Rotor angle:** add the resolver-to-motor offset and any pole-pair ratio. The raw resolver angle is currently used as the electrical angle.
- [ ] **Resolver sampling:** tune the excitation phase, currently `sync_tim1_tim8(0)`.
- [ ] **Resolver offsets:** measure the sine, cosine and excitation ADC offsets. They are assumed to be mid-scale.
- [ ] **Resolver faults:** detect a lost or weak signal.
- [ ] **Current sensing:** calibrate the zero offsets and confirm the sign of each phase.
- [ ] **PI gains:** tune them. All four are placeholders set to `1.0`.
- [ ] **Watchdog:** shorten the 20 s timeout and only pet it while the FOC loop is running.

## Test order

1. [ ] **Board only.** Check clocks, logs, CAN at 500 kbit/s and loop timing. The PWM can't arm unless all six gate drivers respond, so checking it here needs a test-only bypass.
2. [ ] **Gate drivers on low voltage.** Check SPI readback, scope the dead time, and confirm that pulling each nFLT line low stops the PWM.
3. [ ] **Current-limited supply with an R-L load.** Check current signs and scaling, then tune the PI gains.
4. [ ] **Unloaded motor at low voltage.** Align the resolver, then try small Iq commands.

## Not blocking

- [ ] Send phase voltages over CAN. `VOLTAGES` is never set, so `VoltageInfo` is never sent.
- [ ] Send transistor temperatures over CAN. They are only logged.
- [ ] Send the `0x204` fault message described in [faults.md](faults.md).
- [ ] Clean up the 61 build warnings.
