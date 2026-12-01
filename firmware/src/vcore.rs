//! Core voltage regulator.
//!
//! - `vcore-dac` (Max, Ultra up to 205, Supra 400/401): a TPS40305 buck whose output a DS4432
//!   current DAC moves through its feedback node, enabled by PWR_EN (active low), with an INA260
//!   on the 5 V input.
//! - `vcore-tps546` (Ultra 207, Supra 402 and later, Gamma, GammaTurbo): a TPS546D24A buck, or a
//!   stack of them, driven over PMBus, which also measures its input, output and temperature.
//!   The LV08 has three of them in parallel, at their own addresses, set and switched together.

#[cfg(feature = "vcore-dac")]
pub use dac::Vcore;
#[cfg(feature = "vcore-tps546")]
pub use pmbus::{PhaseCount, Tps546Config, Vcore, SWITCH_FREQ_KHZ};

/// What the board measures of its power, each `None` when it can't be read.
#[derive(Clone, Copy, Default)]
pub struct Reading {
    pub power_w: Option<f32>,
    pub vin_v: Option<f32>,
    /// Core voltage of a chip.
    pub vcore_v: Option<f32>,
    pub current_a: Option<f32>,
    /// Regulator temperature (°C), on the boards that measure it.
    pub vr_temp_c: Option<f32>,
    /// A fault the regulator reports.
    pub fault: Option<&'static str>,
}

#[cfg(feature = "vcore-dac")]
mod dac {
    use defmt::{error, info, warn};
    use ds4432::{AsyncDS4432, Status};
    use esp_hal::{
        analog::adc::{Adc, AdcCalCurve, AdcPin},
        gpio::{Input, Output},
        peripherals::{ADC1, GPIO2},
        Async,
    };
    use ina260::AsyncINA260;
    use miner_core::vcore;

    use super::Reading;
    use crate::{board, power::BusDevice};

    /// The ADC input wired to the core supply, calibrated.
    pub type VcorePin = AdcPin<GPIO2<'static>, ADC1<'static>, AdcCalCurve<ADC1<'static>>>;

    pub struct Vcore {
        dac: AsyncDS4432<BusDevice>,
        monitor: AsyncINA260<BusDevice>,
        /// PWR_EN, active low.
        enable: Output<'static>,
        /// The DC jack's sense, high with a plug in.
        plug: Input<'static>,
        adc: Adc<'static, ADC1<'static>, Async>,
        vcore_pin: VcorePin,
    }

    impl Vcore {
        pub fn new(
            dac: AsyncDS4432<BusDevice>,
            monitor: AsyncINA260<BusDevice>,
            enable: Output<'static>,
            plug: Input<'static>,
            adc: Adc<'static, ADC1<'static>, Async>,
            vcore_pin: VcorePin,
        ) -> Self {
            Self {
                dac,
                monitor,
                enable,
                plug,
                adc,
                vcore_pin,
            }
        }

        /// Sets the DAC for `volts`, then enables the regulator: set before, it starts at the target
        /// voltage instead of its nominal ~1.5 V. False when the core power stays off.
        pub async fn on(&mut self, volts: f32) -> bool {
            if !board::asic_power_allowed(|| self.plug.is_high()) {
                error!("the ASIC power enable is off: no DC plug sensed");
                return false;
            }
            if !self.set_voltage(volts).await {
                return false;
            }
            self.enable.set_low();
            true
        }

        /// Moves the output to `volts`, on or off. False when the DAC can't be set.
        pub async fn set_voltage(&mut self, volts: f32) -> bool {
            let current_ua =
                vcore::feedback_current_ua(volts, board::VCORE_RA_OHM, board::VCORE_RB_OHM);
            let status = if current_ua >= 0.0 {
                Status::SourceMicroAmp(current_ua)
            } else {
                Status::SinkMicroAmp(-current_ua)
            };
            if let Err(e) = self.dac.set_status(ds4432::Output::Zero, status).await {
                error!("setting the core voltage failed: {}", e);
                return false;
            }
            info!("core voltage set to {} V", volts);
            true
        }

        pub async fn off(&mut self) {
            self.enable.set_high();
        }

        /// Whether the DAC answers: its output 0 register reads.
        pub async fn test(&mut self) -> bool {
            match self.dac.status(ds4432::Output::Zero).await {
                Ok(status) => {
                    info!("DS4432 output 0: {}", defmt::Debug2Format(&status));
                    true
                }
                Err(e) => {
                    error!("reading the DS4432 failed: {}", e);
                    false
                }
            }
        }

        /// Whether each phase carries at least `min_a`: a single phase here.
        pub async fn phases_carry(&mut self, _phases: u8, _min_a: f32) -> bool {
            true
        }

        /// Logs the input power and the core voltage with the ASIC temperature, and returns them:
        /// the input power, voltage and current, and the core voltage on the ADC (calibrated mV).
        pub async fn log(&mut self, asic_temp: f32) -> Reading {
            let vcore_mv = self.adc.read_oneshot(&mut self.vcore_pin).await;
            let vcore_v = (vcore_mv > 0).then(|| f32::from(vcore_mv) / 1000.0);
            match (
                self.monitor.power().await,
                self.monitor.current().await,
                self.monitor.voltage().await,
            ) {
                (Ok(mw), Ok(ua), Ok(uv)) => {
                    info!(
                        "ASIC {} °C, input {} mW ({} mV, {} mA), core {} mV",
                        asic_temp,
                        mw,
                        uv / 1000,
                        ua / 1000,
                        vcore_mv
                    );
                    Reading {
                        power_w: Some(mw as f32 / 1000.0),
                        vin_v: Some(uv as f32 / 1_000_000.0),
                        vcore_v,
                        current_a: Some(ua as f32 / 1_000_000.0),
                        vr_temp_c: None,
                        fault: None,
                    }
                }
                _ => {
                    warn!(
                        "ASIC {} °C, reading the INA260 failed, core {} mV",
                        asic_temp, vcore_mv
                    );
                    Reading {
                        vcore_v,
                        ..Reading::default()
                    }
                }
            }
        }
    }
}

#[cfg(feature = "vcore-tps546")]
mod pmbus {
    use defmt::{error, info, warn};
    use embassy_time::{Duration, Timer};
    use esp_hal::gpio::Output;
    use pmbus_adapter::{PmbusAdaptor, StatusWord};
    use smbus_adapter::SmbusAdaptor;
    pub use tps546::PhaseCount;
    use tps546::{
        CompensationConfig, OnOffConfig, Operation, PinDetectOverride, StackConfig, SyncConfig,
        Tps546,
    };

    use super::Reading;
    use crate::{board, power::BusDevice};

    /// IC_DEVICE_ID of the TPS546D24A and of the TPS546D24S.
    const DEVICE_IDS: [[u8; 6]; 2] = [
        [0x54, 0x49, 0x54, 0x6D, 0x24, 0x41],
        [0x54, 0x49, 0x54, 0x6D, 0x24, 0x62],
    ];
    /// Time for the TPS546 to answer after power up, then between IC_DEVICE_ID attempts.
    const ID_FIRST_DELAY: Duration = Duration::from_millis(15);
    const ID_RETRY_DELAY: Duration = Duration::from_millis(3);
    const ID_ATTEMPTS: usize = 6;
    /// Time for the ASIC power enable to settle before the regulator is used.
    const ENABLE_SETTLE: Duration = Duration::from_millis(20);

    pub const SWITCH_FREQ_KHZ: f32 = 650.0;
    /// Output limits and margins, relative to VOUT_COMMAND (the TPS546 default format).
    const VOUT_OV_FAULT: f32 = 1.25;
    const VOUT_OV_WARN: f32 = 1.16;
    const VOUT_MARGIN_HIGH: f32 = 1.1;
    const VOUT_MARGIN_LOW: f32 = 0.9;
    const VOUT_UV_WARN: f32 = 0.9;
    const VOUT_UV_FAULT: f32 = 0.75;
    /// Fault responses: input overvoltage, output overcurrent (shut down, no retry), over
    /// temperature (wait for cooling, then retry) and TON_MAX.
    const VIN_OV_FAULT_RESPONSE: u8 = 0xB7;
    const IOUT_OC_FAULT_RESPONSE: u8 = 0xC0;
    const OT_FAULT_RESPONSE: u8 = 0xFF;
    const TON_MAX_FAULT_RESPONSE: u8 = 0x3B;
    const OT_WARN_C: f32 = 105.0;
    const OT_FAULT_C: f32 = 145.0;
    /// Turn-on rise time (ms). The turn-on and turn-off delays, the turn-off fall time and
    /// TON_MAX_FAULT_LIMIT are 0.
    const TON_RISE_MS: f32 = 3.0;

    /// Board-specific TPS546 settings (V, A).
    #[derive(Clone, Copy)]
    pub struct Tps546Config {
        /// PHASE: 0x00 for a single TPS546, 0xFF for every phase of a stack.
        pub phase: u8,
        /// Phases of the stack.
        pub stack: PhaseCount,
        /// SYNC_CONFIG raw value.
        pub sync: u8,
        /// COMPENSATION_CONFIG, `None` to keep the pin-detected one.
        pub compensation: Option<[u8; 5]>,
        pub vin_on: f32,
        pub vin_off: f32,
        pub vin_uv_warn: Option<f32>,
        pub vin_ov_fault: f32,
        pub vout_scale_loop: f32,
        pub vout_min: f32,
        pub vout_max: f32,
        pub iout_oc_warn: f32,
        pub iout_oc_fault: f32,
    }

    /// The TPS546 regulators of the board, at [`board::TPS546_ADDRESSES`]: one, or several in
    /// parallel on the same core supply (LV08), set and switched together.
    type Regulators = [Tps546<BusDevice>; board::TPS546_ADDRESSES.len()];

    type BusError = <BusDevice as embedded_hal_async::i2c::ErrorType>::Error;

    pub struct Vcore {
        tps: Regulators,
        /// ASIC power enable, active high, on the boards that have one.
        enable: Option<Output<'static>>,
        /// Whether the regulators were turned on and not off since.
        on: bool,
    }

    impl Vcore {
        /// `bus` gives a device on the I2C bus for each regulator.
        pub fn new(mut bus: impl FnMut() -> BusDevice, enable: Option<Output<'static>>) -> Self {
            Self {
                tps: board::TPS546_ADDRESSES.map(|address| {
                    Tps546::new(PmbusAdaptor::new(SmbusAdaptor::new(bus())), address)
                }),
                enable,
                on: false,
            }
        }

        /// Moves the output to `volts` for each of the [`board::VOLTAGE_DOMAINS`] in series, the
        /// regulator on. False when out of range or not written; every regulator is written even
        /// when one fails, so that they don't end up at different voltages.
        pub async fn set_voltage(&mut self, volts: f32) -> bool {
            let (config, _) = board::tps546();
            let vout = volts * board::VOLTAGE_DOMAINS as f32;
            if !(config.vout_min..=config.vout_max).contains(&vout) {
                error!(
                    "regulator output {} V outside of {} V to {} V",
                    vout, config.vout_min, config.vout_max
                );
                return false;
            }
            let mut ok = true;
            for (tps, address) in self.tps.iter_mut().zip(board::TPS546_ADDRESSES) {
                if let Err(e) = tps.set_vout_command(vout).await {
                    error!(
                        "setting the output of the TPS546 at {:x} failed: {}",
                        address, e
                    );
                    ok = false;
                }
            }
            if ok {
                info!(
                    "core voltage set to {} V (regulator output {} V)",
                    volts, vout
                );
            }
            ok
        }

        /// Enables the ASIC power, configures the regulators with their output off, then sets the
        /// output to `volts` for each of the [`board::VOLTAGE_DOMAINS`] in series and turns them
        /// on. False when the core power stays off: with one regulator missing or failing, all
        /// stay off, as the others alone could not carry the chips.
        pub async fn on(&mut self, volts: f32) -> bool {
            let (config, frequency) = board::tps546();
            let vout = volts * board::VOLTAGE_DOMAINS as f32;
            if !(config.vout_min..=config.vout_max).contains(&vout) {
                error!(
                    "regulator output {} V outside of {} V to {} V",
                    vout, config.vout_min, config.vout_max
                );
                return false;
            }
            if let Some(enable) = &mut self.enable {
                if !board::asic_power_allowed(|| false) {
                    error!("the ASIC power enable is off in the board's settings");
                    return false;
                }
                enable.set_high();
                Timer::after(ENABLE_SETTLE).await;
            }
            if !self.start(&config, frequency, vout).await {
                self.off().await;
                return false;
            }
            self.on = true;
            for (tps, address) in self.tps.iter_mut().zip(board::TPS546_ADDRESSES) {
                match tps.get_operation().await {
                    Ok(op) if op.on => {}
                    Ok(op) => warn!(
                        "the TPS546 at {:x} OPERATION reads {:x} after turning on",
                        address,
                        op.to_raw()
                    ),
                    Err(e) => warn!(
                        "reading the TPS546 at {:x} OPERATION failed: {}",
                        address, e
                    ),
                }
            }
            info!(
                "core voltage set to {} V (regulator output {} V)",
                volts, vout
            );
            true
        }

        /// Finds, configures and turns on every regulator, in that order; false at the first one
        /// that fails.
        async fn start(&mut self, config: &Tps546Config, frequency: f32, vout: f32) -> bool {
            for (tps, address) in self.tps.iter_mut().zip(board::TPS546_ADDRESSES) {
                if !identify(tps).await {
                    error!("no TPS546 found at {:x}", address);
                    return false;
                }
            }
            for (tps, address) in self.tps.iter_mut().zip(board::TPS546_ADDRESSES) {
                if let Err(e) = configure(tps, config, frequency, vout).await {
                    error!("configuring the TPS546 at {:x} failed: {}", address, e);
                    return false;
                }
            }
            for (tps, address) in self.tps.iter_mut().zip(board::TPS546_ADDRESSES) {
                if let Err(e) = tps.set_operation(Operation::from_raw(0x80)).await {
                    error!("turning the TPS546 at {:x} on failed: {}", address, e);
                    return false;
                }
            }
            true
        }

        pub async fn off(&mut self) {
            self.on = false;
            if let Some(enable) = &mut self.enable {
                enable.set_low();
            }
            for (tps, address) in self.tps.iter_mut().zip(board::TPS546_ADDRESSES) {
                if let Err(e) = tps.set_operation(Operation::from_raw(0x00)).await {
                    error!("turning the TPS546 at {:x} off failed: {}", address, e);
                }
            }
        }

        /// Whether the regulator answers: no DAC on this board.
        pub async fn test(&mut self) -> bool {
            true
        }

        /// Whether each of the `phases` phases of every regulator carries at least `min_a`.
        pub async fn phases_carry(&mut self, phases: u8, min_a: f32) -> bool {
            for (tps, address) in self.tps.iter_mut().zip(board::TPS546_ADDRESSES) {
                if !phases_carry(tps, address, phases, min_a).await {
                    return false;
                }
            }
            true
        }

        /// The fault a regulator's status word reports, the most serious first.
        async fn fault(&mut self) -> Option<&'static str> {
            for (tps, address) in self.tps.iter_mut().zip(board::TPS546_ADDRESSES) {
                if let Some(message) = fault(tps, address).await {
                    return Some(message);
                }
            }
            None
        }

        /// Logs the regulator readings with the ASIC temperature, and returns them: the output
        /// power of the regulators plus [`board::POWER_OFFSET_W`] for the rest of the board, the
        /// input voltage, the output voltage of each voltage domain and the output current; the
        /// highest input voltage, output voltage and temperature of the regulators, and the sum of
        /// their currents. No fault while turned off, as while paused: the status word then only
        /// says the regulator is off, which would be logged at every reading. A regulator that
        /// turned itself off on a fault is still reported.
        pub async fn log(&mut self, asic_temp: f32) -> Reading {
            let (mut power, mut current) = (0.0_f32, 0.0_f32);
            let (mut vin_max, mut vout_max, mut temp_max) = (0.0_f32, 0.0_f32, f32::MIN);
            for (tps, address) in self.tps.iter_mut().zip(board::TPS546_ADDRESSES) {
                match (
                    tps.read_vin().await,
                    tps.read_vout().await,
                    tps.read_iout().await,
                    tps.read_temperature().await,
                ) {
                    (Ok(vin), Ok(vout), Ok(iout), Ok(temp)) => {
                        power += vout * iout;
                        current += iout;
                        vin_max = vin_max.max(vin);
                        vout_max = vout_max.max(vout);
                        temp_max = temp_max.max(temp);
                    }
                    _ => {
                        warn!(
                            "ASIC {} °C, reading the TPS546 at {:x} failed",
                            asic_temp, address
                        );
                        return Reading::default();
                    }
                }
            }
            info!(
                "ASIC {} °C, core {} mW ({} mV, {} mA), input {} mV, regulator {} °C",
                asic_temp,
                (power * 1000.0) as u32,
                (vout_max * 1000.0) as u32,
                (current * 1000.0) as u32,
                (vin_max * 1000.0) as u32,
                temp_max
            );
            let fault = if self.on { self.fault().await } else { None };
            Reading {
                power_w: Some(power + board::POWER_OFFSET_W),
                vin_v: Some(vin_max),
                vcore_v: Some(vout_max / board::VOLTAGE_DOMAINS as f32),
                current_a: Some(current),
                vr_temp_c: Some(temp_max),
                fault,
            }
        }
    }

    /// Whether IC_DEVICE_ID is a TPS546D24A or TPS546D24S.
    async fn identify(tps: &mut Tps546<BusDevice>) -> bool {
        Timer::after(ID_FIRST_DELAY).await;
        for _ in 0..ID_ATTEMPTS {
            if let Ok(id) = tps.get_ic_device_id().await {
                // The block starts with its byte count.
                if DEVICE_IDS
                    .iter()
                    .any(|known| id.get(1..) == Some(&known[..]))
                {
                    return true;
                }
            }
            Timer::after(ID_RETRY_DELAY).await;
        }
        false
    }

    /// Whether each of the `phases` phases of `tps` carries at least `min_a`, read one phase at a
    /// time (PHASE then READ_IOUT); the PHASE setting is restored after.
    async fn phases_carry(
        tps: &mut Tps546<BusDevice>,
        address: u8,
        phases: u8,
        min_a: f32,
    ) -> bool {
        let Ok(original) = tps.get_phase().await else {
            error!("reading PHASE of the TPS546 at {:x} failed", address);
            return false;
        };
        let mut ok = true;
        for phase in 0..phases {
            let current = match tps.set_phase(phase).await {
                Ok(()) => tps.read_iout().await.ok(),
                Err(_) => None,
            };
            match current {
                Some(a) if a >= min_a => info!("TPS546 {:x} phase {}: {} A", address, phase, a),
                Some(a) => {
                    error!(
                        "TPS546 {:x} phase {} carries {} A, less than {} A",
                        address, phase, a, min_a
                    );
                    ok = false;
                    break;
                }
                None => {
                    error!(
                        "reading the current of TPS546 {:x} phase {} failed",
                        address, phase
                    );
                    ok = false;
                    break;
                }
            }
        }
        if tps.set_phase(original).await.is_err() {
            error!(
                "restoring PHASE {:#04x} of the TPS546 at {:x} failed",
                original, address
            );
            ok = false;
        }
        ok
    }

    /// The fault the status word of `tps` reports, the most serious first.
    async fn fault(tps: &mut Tps546<BusDevice>, address: u8) -> Option<&'static str> {
        let status = tps.get_status_word().await.ok()?;
        let faults = [
            (
                StatusWord::VOUT_OV_FAULT,
                "An output overvoltage fault has occurred",
            ),
            (
                StatusWord::IOUT_OC_FAULT,
                "An output overcurrent fault has occurred",
            ),
            (
                StatusWord::VIN_UV_FAULT,
                "An input undervoltage fault has occurred",
            ),
            (
                StatusWord::TEMPERATURE,
                "A temperature fault/warning has occurred",
            ),
            (StatusWord::OFF, "The voltage regulator is turned off"),
        ];
        let fault = faults
            .iter()
            .find(|(flag, _)| status.contains(*flag))
            .map(|(_, message)| *message);
        if let Some(message) = fault {
            warn!(
                "TPS546 {:x} status {:#06x}: {}",
                address,
                status.bits(),
                message
            );
        }
        fault
    }

    /// Writes every setting with the output at `volts`, the output staying off. Nothing is
    /// stored in the NVM.
    async fn configure(
        tps: &mut Tps546<BusDevice>,
        config: &Tps546Config,
        frequency_khz: f32,
        volts: f32,
    ) -> Result<(), BusError> {
        info!(
            "TPS546: phase {:x}, {} kHz, VIN on {} V off {} V, VOUT {} V to {} V, IOUT warn {} A fault {} A",
            config.phase,
            frequency_khz,
            config.vin_on,
            config.vin_off,
            config.vout_min,
            config.vout_max,
            config.iout_oc_warn,
            config.iout_oc_fault
        );
        tps.set_operation(Operation::from_raw(0x00)).await?;
        // power conversion follows OPERATION and the CONTROL pin until configured
        tps.set_on_off_config(OnOffConfig::from_raw(0x1F)).await?;
        tps.init().await?;
        // power conversion follows OPERATION only
        tps.set_on_off_config(OnOffConfig::from_raw(0x1B)).await?;
        tps.set_stack_config(StackConfig {
            phase_count: config.stack,
        })
        .await?;
        tps.set_sync_config(SyncConfig::from_raw(config.sync))
            .await?;
        tps.set_phase(config.phase).await?;
        tps.set_frequency_switch(frequency_khz).await?;
        if let Some(compensation) = config.compensation {
            tps.set_compensation_config(CompensationConfig::from_bytes(compensation))
                .await?;
        }

        if let Some(limit) = config.vin_uv_warn {
            tps.set_vin_uv_warn_limit(limit).await?;
        }
        tps.set_vin_on(config.vin_on).await?;
        tps.set_vin_off(config.vin_off).await?;
        tps.set_vin_ov_fault_limit(config.vin_ov_fault).await?;
        tps.set_vin_ov_fault_response(VIN_OV_FAULT_RESPONSE).await?;

        tps.set_vout_scale_loop(config.vout_scale_loop).await?;
        tps.set_vout_command(volts).await?;
        tps.set_vout_max(config.vout_max).await?;
        tps.set_vout_min(config.vout_min).await?;
        tps.set_vout_ov_fault_limit(VOUT_OV_FAULT).await?;
        tps.set_vout_ov_warn_limit(VOUT_OV_WARN).await?;
        tps.set_vout_margin_high(VOUT_MARGIN_HIGH).await?;
        tps.set_vout_margin_low(VOUT_MARGIN_LOW).await?;
        tps.set_vout_uv_warn_limit(VOUT_UV_WARN).await?;
        tps.set_vout_uv_fault_limit(VOUT_UV_FAULT).await?;

        tps.set_iout_oc_warn_limit(config.iout_oc_warn).await?;
        tps.set_iout_oc_fault_limit(config.iout_oc_fault).await?;
        tps.set_iout_oc_fault_response(IOUT_OC_FAULT_RESPONSE)
            .await?;

        tps.set_ot_warn_limit(OT_WARN_C).await?;
        tps.set_ot_fault_limit(OT_FAULT_C).await?;
        tps.set_ot_fault_response(OT_FAULT_RESPONSE).await?;

        tps.set_ton_delay(0.0).await?;
        tps.set_ton_rise(TON_RISE_MS).await?;
        tps.set_ton_max_fault_limit(0.0).await?;
        tps.set_ton_max_fault_response(TON_MAX_FAULT_RESPONSE)
            .await?;
        tps.set_toff_delay(0.0).await?;
        tps.set_toff_fall(0.0).await?;

        // power up with the pin-detected settings, not the NVM ones
        tps.set_pin_detect_override(PinDetectOverride::from_raw(0xFFFF))
            .await?;
        tps.clear_faults().await
    }
}
