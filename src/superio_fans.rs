//! Super I/O fan monitoring, PWM control, and hardware curve driver via `LpcIO.bin`.
//!
//! Supports Nuvoton (`NCT6779D`, `NCT6791D`–`NCT6799D`) and ITE (`IT8620E`, `IT8686E`,
//! `IT8688E`, `IT8728F`) chips through [`SuperIoBus`], saving original firmware registers
//! before overrides and restoring them on `reset_control`, `reset_all`, or `Drop`.

use crate::ioctl::{NamedHardwareMutex, PawnIoModule, MUTEX_ACCESS_ISABUS};
use crate::{round3, PawnIoError};
use serde::{Deserialize, Serialize};
use std::path::Path;
use std::time::Duration;

pub const MODULE_NAME: &str = "LpcIO.bin";

pub const THERMAL_EMERGENCY_TEMP_C: f32 = 85.0;
pub const CPU_PUMP_IDLE_MIN_DUTY_PCT: u8 = 25;
pub const CPU_PUMP_LOAD_MIN_DUTY_PCT: u8 = 30;
pub const CPU_PUMP_LOAD_TEMP_C: f32 = 50.0;
pub const CHASSIS_LOAD_MIN_DUTY_PCT: u8 = 20;
pub const CHASSIS_LOAD_TEMP_C: f32 = 60.0;

const LDN_NUVOTON_HWM: u8 = 0x0B;
const LDN_ITE_EC: u8 = 0x04;
const REG_BASE_ADDRESS: u8 = 0x60;
const REG_DEVICE_SELECT: u8 = 0x07;
const REG_NUVOTON_IO_LOCK: u8 = 0x28;

const HWM_ADDRESS_OFFSET: u16 = 0x05;
const HWM_DATA_OFFSET: u16 = 0x06;

// Nuvoton NCT67xx hardware monitor register map.
const NUVOTON_BANK_SELECT_REG: u8 = 0x4E;
const NUVOTON_VENDOR_ID: u16 = 0x5CA3;
const NUVOTON_VENDOR_HIGH_REG: u16 = 0x804F;
const NUVOTON_VENDOR_LOW_REG: u8 = 0x4F;
const NUVOTON_MIN_FAN_COUNT: u16 = 0x15;
const NUVOTON_MAX_FAN_COUNT: u16 = 0x1FFF;

const NUVOTON_FAN_COUNT_REGS: [u16; 7] = [0x4B0, 0x4B2, 0x4B4, 0x4B6, 0x4B8, 0x4BA, 0x4CC];
const NUVOTON_PWM_OUT_REGS_STD: [u16; 7] = [0x001, 0x003, 0x011, 0x013, 0x015, 0x017, 0x029];
const NUVOTON_PWM_OUT_REGS_NEW: [u16; 7] = [0x001, 0x003, 0x011, 0x013, 0x015, 0xA09, 0xB09];
const NUVOTON_PWM_MODE_REGS: [u16; 7] = [0x102, 0x202, 0x302, 0x802, 0x902, 0xA02, 0xB02];
const NUVOTON_PWM_CMD_REGS: [u16; 7] = [0x109, 0x209, 0x309, 0x809, 0x909, 0xA09, 0xB09];
const NUVOTON_MODE_MANUAL_BITS: u8 = 0x00;
const NUVOTON_MODE_SMARTFAN4_BITS: u8 = 0x04 << 4;
const NUVOTON_SF4_STEP_UP_OFFSET: u16 = 0x06;
const NUVOTON_SF4_STEP_DOWN_OFFSET: u16 = 0x07;
const NUVOTON_SF4_TEMP_OFFSETS: [u16; 4] = [0x21, 0x22, 0x23, 0x24];
const NUVOTON_SF4_PWM_OFFSETS: [u16; 4] = [0x27, 0x28, 0x29, 0x2A];
const NUVOTON_SF4_CRIT_TEMP_OFFSET: u16 = 0x35;
const NUVOTON_SF4_CRIT_PWM_ENABLE_OFFSET: u16 = 0x36;
const NUVOTON_SF4_CRIT_TOL_OFFSET: u16 = 0x38;
const NUVOTON_TEMP_REGS: [(u16, &str); 4] = [
    (0x490, "System"),
    (0x491, "CPU"),
    (0x492, "Auxiliary #1"),
    (0x493, "Auxiliary #2"),
];

// ITE IT86xx / IT8728F embedded controller register map.
const ITE_VENDOR_IDS: [u8; 2] = [0x90, 0x7F];
const ITE_CONFIG_REG: u8 = 0x00;
const ITE_TACH_16BIT_REG: u8 = 0x0C;
const ITE_FAN_MAIN_CTRL_REG: u8 = 0x13;
const ITE_TEMP_BASE_REG: u8 = 0x29;
const ITE_VENDOR_ID_REG: u8 = 0x58;
const ITE_TACH_LOW_REGS: [u8; 6] = [0x0D, 0x0E, 0x0F, 0x80, 0x82, 0x4C];
const ITE_TACH_HIGH_REGS: [u8; 6] = [0x18, 0x19, 0x1A, 0x81, 0x83, 0x4D];
const ITE_PWM_CTRL_REGS: [u8; 6] = [0x15, 0x16, 0x17, 0x7F, 0xA7, 0xAF];
const ITE_PWM_EXT_REGS: [u8; 6] = [0x63, 0x6B, 0x73, 0x7B, 0xA3, 0xAB];
const ITE_SG_BASE_REGS: [u8; 6] = [0x60, 0x68, 0x70, 0x78, 0xA0, 0xA8];
const ITE_SG_TEMP_OFF_OFFSET: u8 = 0;
const ITE_SG_TEMP_START_OFFSET: u8 = 1;
const ITE_SG_TEMP_FULL_OFFSET: u8 = 2;
const ITE_SG_START_PWM_OFFSET: u8 = 3;
const ITE_SG_CTRL_SLOPE_OFFSET: u8 = 4;
const ITE_SG_DELTA_OFFSET: u8 = 5;

/// Control point for a fan curve.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub struct FanCurvePoint {
    pub temp_c: f32,
    pub duty_pct: u8,
}

/// Temperature reading from a Super I/O sensor channel.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub struct TempReading {
    pub index: usize,
    pub label: String,
    pub temperature_c: f64,
}

/// Fan tachometer and PWM duty reading for a Super I/O channel.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub struct FanChannel {
    pub index: usize,
    pub rpm: Option<f64>,
    pub duty_pct: Option<f64>,
}

/// Full telemetry snapshot from a probed Super I/O chip.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub struct SuperIoSnapshot {
    pub chip: SuperIoChip,
    pub hwm_base: u16,
    pub temperatures: Vec<TempReading>,
    pub fans: Vec<FanChannel>,
}

/// Linearly interpolates a duty cycle percentage from sorted curve points.
/// Fails safe to `100.0` if `points` is empty or `temp_c` is non-finite.
pub fn interpolate_curve(points: &[FanCurvePoint], temp_c: f32) -> f32 {
    if points.is_empty() || !temp_c.is_finite() {
        return 100.0;
    }
    if points.len() == 1 {
        return f32::from(points[0].duty_pct.min(100));
    }

    let first = points[0];
    if temp_c <= first.temp_c {
        return f32::from(first.duty_pct.min(100));
    }
    let last = points[points.len() - 1];
    if temp_c >= last.temp_c {
        return f32::from(last.duty_pct.min(100));
    }

    for window in points.windows(2) {
        let p0 = window[0];
        let p1 = window[1];
        if temp_c <= p1.temp_c {
            let span = p1.temp_c - p0.temp_c;
            if span <= f32::EPSILON {
                return f32::from(p1.duty_pct.min(100));
            }
            let ratio = ((temp_c - p0.temp_c) / span).clamp(0.0, 1.0);
            let d0 = f32::from(p0.duty_pct.min(100));
            let d1 = f32::from(p1.duty_pct.min(100));
            return (d0 + ratio * (d1 - d0)).clamp(0.0, 100.0);
        }
    }

    f32::from(last.duty_pct.min(100))
}

/// Enforces minimum duty floors and thermal emergency override (`100%` at `>= 85 C`).
pub fn apply_safety_guardrails(duty: u8, max_temp_c: f32, is_cpu_or_pump: bool) -> u8 {
    if !max_temp_c.is_finite() || max_temp_c >= THERMAL_EMERGENCY_TEMP_C {
        return 100;
    }
    let clamped = duty.min(100);
    if is_cpu_or_pump {
        let floor = if max_temp_c >= CPU_PUMP_LOAD_TEMP_C {
            CPU_PUMP_LOAD_MIN_DUTY_PCT
        } else {
            CPU_PUMP_IDLE_MIN_DUTY_PCT
        };
        clamped.max(floor)
    } else if max_temp_c >= CHASSIS_LOAD_TEMP_C {
        clamped.max(CHASSIS_LOAD_MIN_DUTY_PCT)
    } else {
        clamped
    }
}

/// Transport abstraction for Super I/O LPC register access.
pub trait SuperIoBus {
    fn enter_config(&mut self, slot: u8) -> bool;
    fn exit_config(&mut self, slot: u8);
    fn read_chip_id(&mut self) -> Result<u16, PawnIoError>;
    fn select_ldn(&mut self, ldn: u8) -> Result<(), PawnIoError>;
    fn read_bar_word(&mut self, reg: u8) -> Result<u16, PawnIoError>;
    fn inb(&mut self, port: u16) -> Result<u8, PawnIoError>;
    fn outb(&mut self, port: u16, val: u8) -> Result<(), PawnIoError>;

    /// Acquires the system ISA bus mutex around atomic register transactions.
    fn lock_hardware(&self) -> Result<Option<NamedHardwareMutex>, PawnIoError> {
        Ok(None)
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum ConfigProtocol {
    Nuvoton,
    Ite,
}

/// `LpcIO.bin` Super I/O transport backed by PawnIO `DeviceIoControl`.
pub struct PawnIoLpcBus {
    module: PawnIoModule,
    register_port: u16,
    bars_scanned: bool,
    protocol: ConfigProtocol,
    ite_key_step: usize,
}

impl PawnIoLpcBus {
    /// Opens an `LpcIO.bin` module from `path`.
    pub fn open_path(path: impl AsRef<Path>) -> Result<Self, PawnIoError> {
        let module = PawnIoModule::load_from_path(path)?;
        Ok(Self::from_module(module))
    }

    /// Opens an `LpcIO.bin` module from `path` after verifying its SHA-256 digest.
    pub fn open_path_verified(
        path: impl AsRef<Path>,
        expected_sha256_hex: &str,
    ) -> Result<Self, PawnIoError> {
        let module = PawnIoModule::load_from_path_verified(path, expected_sha256_hex)?;
        Ok(Self::from_module(module))
    }

    /// Opens an `LpcIO.bin` module from raw bytes.
    pub fn from_bytes(binary: &[u8]) -> Result<Self, PawnIoError> {
        let module = PawnIoModule::load_from_bytes(MODULE_NAME, binary)?;
        Ok(Self::from_module(module))
    }

    /// Opens an `LpcIO.bin` module from raw bytes after verifying its SHA-256 digest.
    pub fn from_bytes_verified(
        binary: &[u8],
        expected_sha256_hex: &str,
    ) -> Result<Self, PawnIoError> {
        let module =
            PawnIoModule::load_from_bytes_verified(MODULE_NAME, binary, expected_sha256_hex)?;
        Ok(Self::from_module(module))
    }

    fn from_module(module: PawnIoModule) -> Self {
        Self {
            module,
            register_port: 0x2E,
            bars_scanned: false,
            protocol: ConfigProtocol::Nuvoton,
            ite_key_step: 0,
        }
    }

    fn slot_register_port(slot: u8) -> Result<u16, PawnIoError> {
        match slot {
            0 => Ok(0x2E),
            1 => Ok(0x4E),
            _ => Err(PawnIoError::InvalidInput(format!(
                "invalid Super I/O slot: {slot}"
            ))),
        }
    }
}

impl SuperIoBus for PawnIoLpcBus {
    fn enter_config(&mut self, slot: u8) -> bool {
        let Ok(reg_port) = Self::slot_register_port(slot) else {
            return false;
        };
        if self
            .module
            .execute("ioctl_select_slot", &[u64::from(slot)], &mut [])
            .is_err()
        {
            return false;
        }
        self.register_port = reg_port;
        self.bars_scanned = false;
        self.protocol = ConfigProtocol::Nuvoton;
        self.ite_key_step = 0;

        self.outb(reg_port, 0x87).is_ok() && self.outb(reg_port, 0x87).is_ok()
    }

    fn exit_config(&mut self, slot: u8) {
        let Ok(reg_port) = Self::slot_register_port(slot) else {
            return;
        };
        match self.protocol {
            ConfigProtocol::Nuvoton => {
                let _ = self.outb(reg_port, 0xAA);
            }
            ConfigProtocol::Ite => {
                if slot == 0 {
                    let _ = self.outb(reg_port, 0x02);
                    let _ = self.outb(reg_port + 1, 0x02);
                }
            }
        }
    }

    fn read_chip_id(&mut self) -> Result<u16, PawnIoError> {
        let mut out = [0u64; 1];
        let count = self
            .module
            .execute("ioctl_superio_inw", &[0x20], &mut out)?;
        if count == 0 {
            return Err(PawnIoError::Protocol(
                "ioctl_superio_inw(0x20) returned no data".to_string(),
            ));
        }
        Ok(out[0] as u16)
    }

    fn select_ldn(&mut self, ldn: u8) -> Result<(), PawnIoError> {
        self.module
            .execute(
                "ioctl_superio_outb",
                &[u64::from(REG_DEVICE_SELECT), u64::from(ldn)],
                &mut [],
            )
            .map(|_| ())
    }

    fn read_bar_word(&mut self, reg: u8) -> Result<u16, PawnIoError> {
        if !self.bars_scanned {
            self.module.execute("ioctl_find_bars", &[], &mut [])?;
            self.bars_scanned = true;
        }
        let mut out = [0u64; 1];
        let count = self
            .module
            .execute("ioctl_superio_inw", &[u64::from(reg)], &mut out)?;
        if count == 0 {
            return Err(PawnIoError::Protocol(format!(
                "ioctl_superio_inw(0x{reg:02X}) returned no data"
            )));
        }
        Ok(out[0] as u16)
    }

    fn inb(&mut self, port: u16) -> Result<u8, PawnIoError> {
        let mut out = [0u64; 1];
        let count = self
            .module
            .execute("ioctl_pio_inb", &[u64::from(port)], &mut out)?;
        if count == 0 {
            return Err(PawnIoError::Protocol(format!(
                "ioctl_pio_inb(0x{port:04X}) returned no data"
            )));
        }
        Ok(out[0] as u8)
    }

    fn outb(&mut self, port: u16, val: u8) -> Result<(), PawnIoError> {
        if port == self.register_port {
            let expected_last = if self.register_port == 0x4E {
                0xAA
            } else {
                0x55
            };
            self.ite_key_step = match (self.ite_key_step, val) {
                (0, 0x87) => 1,
                (1, 0x01) => 2,
                (2, 0x55) => 3,
                (3, b) if b == expected_last => {
                    self.protocol = ConfigProtocol::Ite;
                    0
                }
                (_, 0x87) => 1,
                _ => 0,
            };
        }

        self.module
            .execute(
                "ioctl_pio_outb",
                &[u64::from(port), u64::from(val)],
                &mut [],
            )
            .map(|_| ())
    }

    fn lock_hardware(&self) -> Result<Option<NamedHardwareMutex>, PawnIoError> {
        NamedHardwareMutex::acquire(MUTEX_ACCESS_ISABUS).map(Some)
    }
}

/// Supported Nuvoton and ITE Super I/O chip models.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub enum SuperIoChip {
    Nct6779D,
    Nct6791D,
    Nct6792D,
    Nct6792DA,
    Nct6793D,
    Nct6795D,
    Nct6796D,
    Nct6796DR,
    Nct6797D,
    Nct6798D,
    Nct6799D,
    It8620E,
    It8686E,
    It8688E,
    It8728F,
}

impl SuperIoChip {
    pub fn from_nuvoton_id(chip_id: u16) -> Option<Self> {
        if (chip_id & 0xFFF0) == 0xC560 {
            return Some(Self::Nct6779D);
        }
        match chip_id {
            0xC803 => Some(Self::Nct6791D),
            0xC911 => Some(Self::Nct6792D),
            0xC913 => Some(Self::Nct6792DA),
            0xD121 => Some(Self::Nct6793D),
            0xD352 => Some(Self::Nct6795D),
            0xD423 => Some(Self::Nct6796D),
            0xD42A => Some(Self::Nct6796DR),
            0xD451 => Some(Self::Nct6797D),
            0xD42B => Some(Self::Nct6798D),
            0xD802 => Some(Self::Nct6799D),
            _ => None,
        }
    }

    pub fn from_ite_id(chip_id: u16) -> Option<Self> {
        match chip_id {
            0x8620 => Some(Self::It8620E),
            0x8686 => Some(Self::It8686E),
            0x8688 => Some(Self::It8688E),
            0x8728 => Some(Self::It8728F),
            _ => None,
        }
    }

    pub fn slug(self) -> &'static str {
        match self {
            Self::Nct6779D => "nct6779d",
            Self::Nct6791D => "nct6791d",
            Self::Nct6792D => "nct6792d",
            Self::Nct6792DA => "nct6792da",
            Self::Nct6793D => "nct6793d",
            Self::Nct6795D => "nct6795d",
            Self::Nct6796D => "nct6796d",
            Self::Nct6796DR => "nct6796dr",
            Self::Nct6797D => "nct6797d",
            Self::Nct6798D => "nct6798d",
            Self::Nct6799D => "nct6799d",
            Self::It8620E => "it8620e",
            Self::It8686E => "it8686e",
            Self::It8688E => "it8688e",
            Self::It8728F => "it8728f",
        }
    }

    pub fn display_name(self) -> &'static str {
        match self {
            Self::Nct6779D => "Nuvoton NCT6779D",
            Self::Nct6791D => "Nuvoton NCT6791D",
            Self::Nct6792D => "Nuvoton NCT6792D",
            Self::Nct6792DA => "Nuvoton NCT6792D-A",
            Self::Nct6793D => "Nuvoton NCT6793D",
            Self::Nct6795D => "Nuvoton NCT6795D",
            Self::Nct6796D => "Nuvoton NCT6796D",
            Self::Nct6796DR => "Nuvoton NCT6796D-R",
            Self::Nct6797D => "Nuvoton NCT6797D",
            Self::Nct6798D => "Nuvoton NCT6798D",
            Self::Nct6799D => "Nuvoton NCT6799D",
            Self::It8620E => "ITE IT8620E",
            Self::It8686E => "ITE IT8686E",
            Self::It8688E => "ITE IT8688E",
            Self::It8728F => "ITE IT8728F",
        }
    }

    fn is_nuvoton(self) -> bool {
        matches!(
            self,
            Self::Nct6779D
                | Self::Nct6791D
                | Self::Nct6792D
                | Self::Nct6792DA
                | Self::Nct6793D
                | Self::Nct6795D
                | Self::Nct6796D
                | Self::Nct6796DR
                | Self::Nct6797D
                | Self::Nct6798D
                | Self::Nct6799D
        )
    }

    pub fn fan_count(self) -> usize {
        match self {
            Self::Nct6779D => 5,
            Self::Nct6791D
            | Self::Nct6792D
            | Self::Nct6792DA
            | Self::Nct6793D
            | Self::Nct6795D
            | Self::Nct6796D => 6,
            Self::Nct6796DR | Self::Nct6797D | Self::Nct6798D | Self::Nct6799D => 7,
            Self::It8620E | Self::It8728F => 5,
            Self::It8686E | Self::It8688E => 6,
        }
    }

    pub fn control_count(self) -> usize {
        match self {
            Self::Nct6779D => 5,
            Self::Nct6791D
            | Self::Nct6792D
            | Self::Nct6792DA
            | Self::Nct6793D
            | Self::Nct6795D
            | Self::Nct6796D => 6,
            Self::Nct6796DR | Self::Nct6797D | Self::Nct6798D | Self::Nct6799D => 7,
            Self::It8620E | Self::It8686E | Self::It8688E => 5,
            Self::It8728F => 3,
        }
    }

    pub fn supports_hardware_curve(self) -> bool {
        true
    }

    fn temp_count(self) -> usize {
        match self {
            Self::It8620E | Self::It8728F => 3,
            Self::It8686E => 7,
            Self::It8688E => 6,
            _ => NUVOTON_TEMP_REGS.len(),
        }
    }

    fn uses_new_pwm_out_table(self) -> bool {
        matches!(self, Self::Nct6797D | Self::Nct6798D | Self::Nct6799D)
    }

    fn needs_io_space_unlock(self) -> bool {
        self.is_nuvoton() && self != Self::Nct6779D
    }
}

/// Decodes a Nuvoton 13-bit tachometer counter (`high << 5 | (low & 0x1F)`) into RPM.
pub fn decode_nuvoton_rpm(high: u8, low: u8) -> Option<f64> {
    let count = (u16::from(high) << 5) | (u16::from(low) & 0x1F);
    if count >= NUVOTON_MAX_FAN_COUNT {
        Some(0.0)
    } else if count >= NUVOTON_MIN_FAN_COUNT {
        Some(1_350_000.0 / f64::from(count))
    } else {
        None
    }
}

/// Decodes an ITE 16-bit tachometer counter (`low | (high << 8)`) into RPM.
pub fn decode_ite_16bit_rpm(low: u8, high: u8) -> Option<f64> {
    let count = u16::from(low) | (u16::from(high) << 8);
    if count > 0x3F {
        if count < u16::MAX {
            Some(1_350_000.0 / (f64::from(count) * 2.0))
        } else {
            Some(0.0)
        }
    } else {
        None
    }
}

/// Converts a duty percentage (`0.0..=100.0`) to an 8-bit PWM byte (`0..=255`).
pub fn duty_percent_to_pwm_byte(percent: f64) -> Result<u8, PawnIoError> {
    if !percent.is_finite() {
        return Err(PawnIoError::InvalidInput(
            "fan duty percentage must be finite".to_string(),
        ));
    }
    let clamped = percent.clamp(0.0, 100.0);
    Ok((clamped * 255.0 / 100.0).round().clamp(0.0, 255.0) as u8)
}

fn is_invalid_runtime_base(address: u16) -> bool {
    address < 0x100 || (address & 0xF007) != 0
}

fn nuvoton_channel_bank_base(idx: usize) -> u16 {
    NUVOTON_PWM_MODE_REGS[idx] & 0xFF00
}

/// 4-point autonomous hardware fan curve (`Nuvoton SmartFan IV` / `ITE SmartGuardian`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub struct HardwareFanCurve {
    pub points: [(u8, u8); 4],
    pub critical_temp_c: u8,
    pub hysteresis_c: u8,
    pub is_cpu_or_pump: bool,
}

/// Resamples an arbitrary fan curve into a monotonic 4-point [`HardwareFanCurve`]
/// enforcing safety floors and `100%` duty at `85 C`.
pub fn fit_curve_to_hardware(
    points: &[FanCurvePoint],
    hysteresis_c: f32,
    is_cpu_or_pump: bool,
    min_start_pct: Option<u8>,
) -> HardwareFanCurve {
    let mut sorted: Vec<FanCurvePoint> = points
        .iter()
        .copied()
        .filter(|p| p.temp_c.is_finite())
        .collect();
    sorted.sort_by(|a, b| a.temp_c.total_cmp(&b.temp_c));

    let crit = THERMAL_EMERGENCY_TEMP_C.round() as u8;
    let hyst = if hysteresis_c.is_finite() {
        hysteresis_c.round().clamp(1.0, 7.0) as u8
    } else {
        3
    };

    if sorted.is_empty() {
        let defaults = [(35u8, 32u8), (50, 45), (68, 70), (crit, 100)];
        let mut out = [(0u8, 0u8); 4];
        for (i, &(t, raw_d)) in defaults.iter().enumerate() {
            let mut d = apply_safety_guardrails(raw_d, f32::from(t), is_cpu_or_pump);
            if d > 0 {
                if let Some(min_start) = min_start_pct {
                    d = d.max(min_start.min(100));
                }
            }
            if i == 3 {
                d = 100;
            }
            if i > 0 {
                d = d.max(out[i - 1].1);
            }
            out[i] = (t, d);
        }
        return HardwareFanCurve {
            points: out,
            critical_temp_c: crit,
            hysteresis_c: hyst,
            is_cpu_or_pump,
        };
    }

    let first = sorted[0];
    let last = sorted[sorted.len() - 1];
    let t1 = first.temp_c.round().clamp(20.0, 75.0) as u8;
    let last_t = last
        .temp_c
        .round()
        .clamp(f32::from(t1) + 3.0, f32::from(crit)) as u8;
    let t4 = if last.duty_pct >= 100 && last.temp_c <= f32::from(crit) {
        last_t.max(t1.saturating_add(3)).min(crit)
    } else {
        crit
    };

    let (mut t2, mut t3) = if is_cpu_or_pump && t1 < 50 && t4 >= 52 {
        (50u8, ((50u16 + u16::from(t4)) / 2) as u8)
    } else if !is_cpu_or_pump
        && t1 < 60
        && t4 >= 62
        && interpolate_curve(&sorted, 60.0) < f32::from(CHASSIS_LOAD_MIN_DUTY_PCT)
    {
        if 60u8.saturating_sub(t1) <= t4.saturating_sub(60) {
            (60u8, ((60u16 + u16::from(t4)) / 2) as u8)
        } else {
            (((u16::from(t1) + 60u16) / 2) as u8, 60u8)
        }
    } else {
        let span = u16::from(t4.saturating_sub(t1));
        let a = (u16::from(t1) + (span + 1) / 3) as u8;
        let b = (u16::from(t1) + (2 * span + 1) / 3) as u8;
        (a, b)
    };

    t2 = t2.max(t1.saturating_add(1)).min(t4.saturating_sub(2));
    t3 = t3.max(t2.saturating_add(1)).min(t4.saturating_sub(1));

    let temps = [t1, t2, t3, t4];
    let mut out = [(0u8, 0u8); 4];
    for (i, &t) in temps.iter().enumerate() {
        let raw_d = if i == 3 && t >= crit {
            100
        } else {
            interpolate_curve(&sorted, f32::from(t))
                .round()
                .clamp(0.0, 100.0) as u8
        };
        let mut d = apply_safety_guardrails(raw_d, f32::from(t), is_cpu_or_pump);
        if d > 0 {
            if let Some(min_start) = min_start_pct {
                d = d.max(min_start.min(100));
            }
        }
        if i == 3 {
            d = 100;
        }
        if i > 0 {
            d = d.max(out[i - 1].1);
        }
        out[i] = (t, d);
    }

    HardwareFanCurve {
        points: out,
        critical_temp_c: crit,
        hysteresis_c: hyst,
        is_cpu_or_pump,
    }
}

/// Saved Nuvoton SmartFan IV registers for one channel.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub struct SavedNuvotonSmartFan4 {
    pub temps: [u8; 4],
    pub pwms: [u8; 4],
    pub critical_temp: u8,
    #[serde(default)]
    pub critical_pwm_enable: u8,
    pub critical_temp_tolerance: u8,
    pub step_up_time: u8,
    pub step_down_time: u8,
}

/// Saved Nuvoton PWM registers for one channel.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub struct SavedNuvotonRegister {
    pub channel: usize,
    pub mode: u8,
    pub pwm_command: u8,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub smartfan4: Option<SavedNuvotonSmartFan4>,
}

/// Saved ITE SmartGuardian registers for one channel.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub struct SavedIteSmartGuardian {
    pub temp_off: u8,
    pub temp_start: u8,
    pub temp_full: u8,
    pub start_pwm: u8,
    pub ctrl_slope: u8,
    #[serde(default)]
    pub delta_temp: u8,
}

/// Saved ITE PWM registers for one channel.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub struct SavedIteRegister {
    pub channel: usize,
    pub pwm_ctrl: u8,
    pub pwm_ext: u8,
    pub main_output_enabled: bool,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub smart_guardian: Option<SavedIteSmartGuardian>,
}

/// Serializable backup of original BIOS/EC fan registers captured before writes.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(tag = "vendor", rename_all = "camelCase")]
pub enum SavedSuperIoBackup {
    Nuvoton {
        chip: String,
        hwm_base: u16,
        channels: Vec<SavedNuvotonRegister>,
    },
    Ite {
        chip: String,
        hwm_base: u16,
        channels: Vec<SavedIteRegister>,
    },
}

#[derive(Debug, Clone, Copy, Default)]
struct NuvotonSavedChannel {
    saved: bool,
    mode: u8,
    pwm_command: u8,
    smartfan4: Option<SavedNuvotonSmartFan4>,
}

#[derive(Debug, Clone, Copy, Default)]
struct IteSavedChannel {
    saved: bool,
    pwm_ctrl: u8,
    pwm_ext: u8,
    main_output_enabled: bool,
    smart_guardian: Option<SavedIteSmartGuardian>,
}

#[derive(Debug)]
enum ChipControlBackup {
    Nuvoton([NuvotonSavedChannel; 7]),
    Ite([IteSavedChannel; 6]),
}

/// Super I/O fan controller with firmware register backup and restore on `Drop`.
pub struct SuperIoFanController<B: SuperIoBus> {
    bus: B,
    chip: SuperIoChip,
    hwm_base: u16,
    ite_fans_disabled: [bool; 6],
    backup: ChipControlBackup,
}

impl<B: SuperIoBus> SuperIoFanController<B> {
    /// Probes slots `0` (`0x2E/0x2F`) and `1` (`0x4E/0x4F`) for a supported chip.
    pub fn probe(mut bus: B) -> Result<Option<Self>, PawnIoError> {
        let _lock = bus.lock_hardware()?;

        for slot in [0u8, 1u8] {
            if let Some(controller) = Self::probe_slot(&mut bus, slot)? {
                return Ok(Some(Self {
                    bus,
                    chip: controller.chip,
                    hwm_base: controller.hwm_base,
                    ite_fans_disabled: controller.ite_fans_disabled,
                    backup: controller.backup,
                }));
            }
        }

        Ok(None)
    }

    fn probe_slot(bus: &mut B, slot: u8) -> Result<Option<ProbedController>, PawnIoError> {
        let reg_port = if slot == 0 { 0x2E } else { 0x4E };
        let val_port = reg_port + 1;

        if bus.enter_config(slot) {
            let chip_id = bus.read_chip_id()?;
            if let Some(chip) = SuperIoChip::from_nuvoton_id(chip_id) {
                bus.select_ldn(LDN_NUVOTON_HWM)?;
                let addr = bus.read_bar_word(REG_BASE_ADDRESS)?;
                std::thread::sleep(Duration::from_millis(1));
                let verify = bus.read_bar_word(REG_BASE_ADDRESS)?;

                if addr == verify && !is_invalid_runtime_base(addr) {
                    if chip.needs_io_space_unlock() {
                        bus.outb(reg_port, REG_NUVOTON_IO_LOCK)?;
                        let options = bus.inb(val_port)?;
                        if (options & 0x10) != 0 {
                            bus.outb(reg_port, REG_NUVOTON_IO_LOCK)?;
                            bus.outb(val_port, options & !0x10)?;
                        }
                    }
                    bus.exit_config(slot);

                    let vendor_high =
                        Self::read_nuvoton_hwm_raw(bus, addr, NUVOTON_VENDOR_HIGH_REG)?;
                    let vendor_low =
                        Self::read_nuvoton_hwm_raw(bus, addr, u16::from(NUVOTON_VENDOR_LOW_REG))?;
                    let vendor_id = (u16::from(vendor_high) << 8) | u16::from(vendor_low);
                    if vendor_id == NUVOTON_VENDOR_ID {
                        return Ok(Some(ProbedController {
                            chip,
                            hwm_base: addr,
                            ite_fans_disabled: [false; 6],
                            backup: ChipControlBackup::Nuvoton([NuvotonSavedChannel::default(); 7]),
                        }));
                    }
                } else {
                    bus.exit_config(slot);
                }
            } else if chip_id != 0x0000 && chip_id != 0xFFFF {
                bus.exit_config(slot);
            }
        }

        let should_enter_ite = slot != 1 || matches!(bus.read_chip_id(), Ok(0xFFFF) | Err(_));
        if should_enter_ite {
            let last_key = if slot == 1 { 0xAA } else { 0x55 };
            for key in [0x87u8, 0x01, 0x55, last_key] {
                if bus.outb(reg_port, key).is_err() {
                    return Ok(None);
                }
            }
        }

        let chip_id = bus.read_chip_id()?;
        if let Some(chip) = SuperIoChip::from_ite_id(chip_id) {
            bus.select_ldn(LDN_ITE_EC)?;
            let addr = bus.read_bar_word(REG_BASE_ADDRESS)?;
            std::thread::sleep(Duration::from_millis(1));
            let verify = bus.read_bar_word(REG_BASE_ADDRESS)?;
            bus.exit_config(slot);

            if addr == verify && !is_invalid_runtime_base(addr) {
                let vendor = Self::read_ite_hwm_raw(bus, addr, ITE_VENDOR_ID_REG)?;
                let config = Self::read_ite_hwm_raw(bus, addr, ITE_CONFIG_REG)?;
                if ITE_VENDOR_IDS.contains(&vendor) && (config & 0x10) != 0 {
                    let modes = Self::read_ite_hwm_raw(bus, addr, ITE_TACH_16BIT_REG)?;
                    let mut disabled = [false; 6];
                    if chip.fan_count() >= 5 {
                        disabled[3] = (modes & (1 << 4)) == 0;
                        disabled[4] = (modes & (1 << 5)) == 0;
                    }
                    if chip.fan_count() >= 6 {
                        disabled[5] = (modes & (1 << 2)) == 0;
                    }
                    return Ok(Some(ProbedController {
                        chip,
                        hwm_base: addr,
                        ite_fans_disabled: disabled,
                        backup: ChipControlBackup::Ite([IteSavedChannel::default(); 6]),
                    }));
                }
            }
        } else if chip_id != 0x0000 && chip_id != 0xFFFF {
            let _ = bus.outb(reg_port, 0x02);
            let _ = bus.outb(val_port, 0x02);
        }

        Ok(None)
    }

    pub fn chip(&self) -> SuperIoChip {
        self.chip
    }

    pub fn hwm_base(&self) -> u16 {
        self.hwm_base
    }

    pub fn bus(&self) -> &B {
        &self.bus
    }

    pub fn bus_mut(&mut self) -> &mut B {
        &mut self.bus
    }

    fn read_nuvoton_hwm_raw(bus: &mut B, base: u16, addr: u16) -> Result<u8, PawnIoError> {
        let bank = (addr >> 8) as u8;
        let reg = (addr & 0xFF) as u8;
        bus.outb(base + HWM_ADDRESS_OFFSET, NUVOTON_BANK_SELECT_REG)?;
        bus.outb(base + HWM_DATA_OFFSET, bank)?;
        bus.outb(base + HWM_ADDRESS_OFFSET, reg)?;
        bus.inb(base + HWM_DATA_OFFSET)
    }

    fn write_nuvoton_hwm_raw(
        bus: &mut B,
        base: u16,
        addr: u16,
        val: u8,
    ) -> Result<(), PawnIoError> {
        let bank = (addr >> 8) as u8;
        let reg = (addr & 0xFF) as u8;
        bus.outb(base + HWM_ADDRESS_OFFSET, NUVOTON_BANK_SELECT_REG)?;
        bus.outb(base + HWM_DATA_OFFSET, bank)?;
        bus.outb(base + HWM_ADDRESS_OFFSET, reg)?;
        bus.outb(base + HWM_DATA_OFFSET, val)
    }

    fn read_ite_hwm_raw(bus: &mut B, base: u16, reg: u8) -> Result<u8, PawnIoError> {
        bus.outb(base + HWM_ADDRESS_OFFSET, reg)?;
        bus.inb(base + HWM_DATA_OFFSET)
    }

    fn write_ite_hwm_raw(bus: &mut B, base: u16, reg: u8, val: u8) -> Result<(), PawnIoError> {
        bus.outb(base + HWM_ADDRESS_OFFSET, reg)?;
        bus.outb(base + HWM_DATA_OFFSET, val)
    }

    fn validate_channel(&self, channel: usize) -> Result<usize, PawnIoError> {
        if channel < self.chip.control_count() {
            Ok(channel)
        } else {
            Err(PawnIoError::InvalidChannel { channel })
        }
    }

    /// Reads current temperatures, fan RPMs, and PWM duty cycles.
    pub fn read_snapshot(&mut self) -> Result<SuperIoSnapshot, PawnIoError> {
        let _lock = self.bus.lock_hardware()?;
        if self.chip.is_nuvoton() {
            self.read_nuvoton_snapshot()
        } else {
            self.read_ite_snapshot()
        }
    }

    fn read_nuvoton_snapshot(&mut self) -> Result<SuperIoSnapshot, PawnIoError> {
        let mut temperatures = Vec::new();
        for (index, (reg, label)) in NUVOTON_TEMP_REGS.iter().copied().enumerate() {
            let raw = Self::read_nuvoton_hwm_raw(&mut self.bus, self.hwm_base, reg)? as i8;
            if raw > 0 && raw < i8::MAX {
                temperatures.push(TempReading {
                    index,
                    label: label.to_string(),
                    temperature_c: f64::from(raw),
                });
            }
        }

        let pwm_out_regs = if self.chip.uses_new_pwm_out_table() {
            &NUVOTON_PWM_OUT_REGS_NEW
        } else {
            &NUVOTON_PWM_OUT_REGS_STD
        };

        let channel_count = self.chip.fan_count().max(self.chip.control_count());
        let mut fans = Vec::with_capacity(channel_count);
        for index in 0..channel_count {
            let rpm = if index < self.chip.fan_count() {
                let reg = NUVOTON_FAN_COUNT_REGS[index];
                let high = Self::read_nuvoton_hwm_raw(&mut self.bus, self.hwm_base, reg)?;
                let low = Self::read_nuvoton_hwm_raw(&mut self.bus, self.hwm_base, reg + 1)?;
                decode_nuvoton_rpm(high, low).map(round3)
            } else {
                None
            };

            let duty_pct = if index < self.chip.control_count() {
                let raw =
                    Self::read_nuvoton_hwm_raw(&mut self.bus, self.hwm_base, pwm_out_regs[index])?;
                Some(round3((f64::from(raw) / 2.55).clamp(0.0, 100.0)))
            } else {
                None
            };

            fans.push(FanChannel {
                index,
                rpm,
                duty_pct,
            });
        }

        Ok(SuperIoSnapshot {
            chip: self.chip,
            hwm_base: self.hwm_base,
            temperatures,
            fans,
        })
    }

    fn read_ite_snapshot(&mut self) -> Result<SuperIoSnapshot, PawnIoError> {
        let mut temperatures = Vec::new();
        for index in 0..self.chip.temp_count() {
            let raw = Self::read_ite_hwm_raw(
                &mut self.bus,
                self.hwm_base,
                ITE_TEMP_BASE_REG + index as u8,
            )? as i8;
            if raw > 0 && raw < i8::MAX {
                let label = match index {
                    0 => "System".to_string(),
                    1 => "CPU".to_string(),
                    _ => format!("Temp #{}", index + 1),
                };
                temperatures.push(TempReading {
                    index,
                    label,
                    temperature_c: f64::from(raw),
                });
            }
        }

        let channel_count = self.chip.fan_count().max(self.chip.control_count());
        let mut fans = Vec::with_capacity(channel_count);
        for index in 0..channel_count {
            let rpm = if index < self.chip.fan_count() && !self.ite_fans_disabled[index] {
                let low =
                    Self::read_ite_hwm_raw(&mut self.bus, self.hwm_base, ITE_TACH_LOW_REGS[index])?;
                let high = Self::read_ite_hwm_raw(
                    &mut self.bus,
                    self.hwm_base,
                    ITE_TACH_HIGH_REGS[index],
                )?;
                decode_ite_16bit_rpm(low, high).map(round3)
            } else {
                None
            };

            let duty_pct = if index < self.chip.control_count() {
                let ext =
                    Self::read_ite_hwm_raw(&mut self.bus, self.hwm_base, ITE_PWM_EXT_REGS[index])?;
                Some((f64::from(ext) * 100.0 / 255.0).round().clamp(0.0, 100.0))
            } else {
                None
            };

            fans.push(FanChannel {
                index,
                rpm,
                duty_pct,
            });
        }

        Ok(SuperIoSnapshot {
            chip: self.chip,
            hwm_base: self.hwm_base,
            temperatures,
            fans,
        })
    }

    pub fn supports_hardware_curve(&self) -> bool {
        self.chip.supports_hardware_curve()
    }

    fn ensure_channel_backup_locked(&mut self, idx: usize) -> Result<(), PawnIoError> {
        match &mut self.backup {
            ChipControlBackup::Nuvoton(saved) => {
                if !saved[idx].saved {
                    let bank = nuvoton_channel_bank_base(idx);
                    let orig_mode = Self::read_nuvoton_hwm_raw(
                        &mut self.bus,
                        self.hwm_base,
                        NUVOTON_PWM_MODE_REGS[idx],
                    )?;
                    let orig_cmd = Self::read_nuvoton_hwm_raw(
                        &mut self.bus,
                        self.hwm_base,
                        NUVOTON_PWM_CMD_REGS[idx],
                    )?;
                    let mut temps = [0u8; 4];
                    for (i, &off) in NUVOTON_SF4_TEMP_OFFSETS.iter().enumerate() {
                        temps[i] =
                            Self::read_nuvoton_hwm_raw(&mut self.bus, self.hwm_base, bank | off)?;
                    }
                    let mut pwms = [0u8; 4];
                    for (i, &off) in NUVOTON_SF4_PWM_OFFSETS.iter().enumerate() {
                        pwms[i] =
                            Self::read_nuvoton_hwm_raw(&mut self.bus, self.hwm_base, bank | off)?;
                    }
                    let critical_temp = Self::read_nuvoton_hwm_raw(
                        &mut self.bus,
                        self.hwm_base,
                        bank | NUVOTON_SF4_CRIT_TEMP_OFFSET,
                    )?;
                    let critical_pwm_enable = Self::read_nuvoton_hwm_raw(
                        &mut self.bus,
                        self.hwm_base,
                        bank | NUVOTON_SF4_CRIT_PWM_ENABLE_OFFSET,
                    )?;
                    let critical_temp_tolerance = Self::read_nuvoton_hwm_raw(
                        &mut self.bus,
                        self.hwm_base,
                        bank | NUVOTON_SF4_CRIT_TOL_OFFSET,
                    )?;
                    let step_up_time = Self::read_nuvoton_hwm_raw(
                        &mut self.bus,
                        self.hwm_base,
                        bank | NUVOTON_SF4_STEP_UP_OFFSET,
                    )?;
                    let step_down_time = Self::read_nuvoton_hwm_raw(
                        &mut self.bus,
                        self.hwm_base,
                        bank | NUVOTON_SF4_STEP_DOWN_OFFSET,
                    )?;
                    saved[idx] = NuvotonSavedChannel {
                        saved: true,
                        mode: orig_mode,
                        pwm_command: orig_cmd,
                        smartfan4: Some(SavedNuvotonSmartFan4 {
                            temps,
                            pwms,
                            critical_temp,
                            critical_pwm_enable,
                            critical_temp_tolerance,
                            step_up_time,
                            step_down_time,
                        }),
                    };
                }
            }
            ChipControlBackup::Ite(saved) => {
                if !saved[idx].saved {
                    let orig_ctrl = Self::read_ite_hwm_raw(
                        &mut self.bus,
                        self.hwm_base,
                        ITE_PWM_CTRL_REGS[idx],
                    )?;
                    let orig_ext = Self::read_ite_hwm_raw(
                        &mut self.bus,
                        self.hwm_base,
                        ITE_PWM_EXT_REGS[idx],
                    )?;
                    let main_enabled = if idx < 3 {
                        (Self::read_ite_hwm_raw(
                            &mut self.bus,
                            self.hwm_base,
                            ITE_FAN_MAIN_CTRL_REG,
                        )? & (1 << idx))
                            != 0
                    } else {
                        false
                    };
                    let base = ITE_SG_BASE_REGS[idx];
                    let temp_off = Self::read_ite_hwm_raw(
                        &mut self.bus,
                        self.hwm_base,
                        base + ITE_SG_TEMP_OFF_OFFSET,
                    )?;
                    let temp_start = Self::read_ite_hwm_raw(
                        &mut self.bus,
                        self.hwm_base,
                        base + ITE_SG_TEMP_START_OFFSET,
                    )?;
                    let temp_full = Self::read_ite_hwm_raw(
                        &mut self.bus,
                        self.hwm_base,
                        base + ITE_SG_TEMP_FULL_OFFSET,
                    )?;
                    let ctrl_slope = Self::read_ite_hwm_raw(
                        &mut self.bus,
                        self.hwm_base,
                        base + ITE_SG_CTRL_SLOPE_OFFSET,
                    )?;
                    let delta_temp = Self::read_ite_hwm_raw(
                        &mut self.bus,
                        self.hwm_base,
                        base + ITE_SG_DELTA_OFFSET,
                    )?;
                    saved[idx] = IteSavedChannel {
                        saved: true,
                        pwm_ctrl: orig_ctrl,
                        pwm_ext: orig_ext,
                        main_output_enabled: main_enabled,
                        smart_guardian: Some(SavedIteSmartGuardian {
                            temp_off,
                            temp_start,
                            temp_full,
                            start_pwm: orig_ext,
                            ctrl_slope,
                            delta_temp,
                        }),
                    };
                }
            }
        }
        Ok(())
    }

    /// Captures original firmware registers for `channel` without mutating hardware.
    pub fn capture_channel_backup(
        &mut self,
        channel: usize,
    ) -> Result<SavedSuperIoBackup, PawnIoError> {
        let idx = self.validate_channel(channel)?;
        let _lock = self.bus.lock_hardware()?;
        self.ensure_channel_backup_locked(idx)?;
        Ok(self.saved_firmware_backup())
    }

    /// Returns a serializable snapshot of all backed-up channels.
    pub fn saved_firmware_backup(&self) -> SavedSuperIoBackup {
        match &self.backup {
            ChipControlBackup::Nuvoton(saved) => SavedSuperIoBackup::Nuvoton {
                chip: self.chip.slug().to_string(),
                hwm_base: self.hwm_base,
                channels: saved
                    .iter()
                    .enumerate()
                    .filter(|(_, ch)| ch.saved)
                    .map(|(channel, ch)| SavedNuvotonRegister {
                        channel,
                        mode: ch.mode,
                        pwm_command: ch.pwm_command,
                        smartfan4: ch.smartfan4,
                    })
                    .collect(),
            },
            ChipControlBackup::Ite(saved) => SavedSuperIoBackup::Ite {
                chip: self.chip.slug().to_string(),
                hwm_base: self.hwm_base,
                channels: saved
                    .iter()
                    .enumerate()
                    .filter(|(_, ch)| ch.saved)
                    .map(|(channel, ch)| SavedIteRegister {
                        channel,
                        pwm_ctrl: ch.pwm_ctrl,
                        pwm_ext: ch.pwm_ext,
                        main_output_enabled: ch.main_output_enabled,
                        smart_guardian: ch.smart_guardian,
                    })
                    .collect(),
            },
        }
    }

    /// Loads a persisted firmware backup after verifying chip slug and HWM base address.
    pub fn load_saved_backup(
        &mut self,
        snapshot: &SavedSuperIoBackup,
    ) -> Result<usize, PawnIoError> {
        let count = self.chip.control_count();
        match (&mut self.backup, snapshot) {
            (
                ChipControlBackup::Nuvoton(saved),
                SavedSuperIoBackup::Nuvoton {
                    chip,
                    hwm_base,
                    channels,
                },
            ) => {
                if chip != self.chip.slug() || *hwm_base != self.hwm_base {
                    return Err(PawnIoError::BackupMismatch(format!(
                        "{chip} @ 0x{hwm_base:04X} != {} @ 0x{:04X}",
                        self.chip.slug(),
                        self.hwm_base
                    )));
                }
                let mut loaded = 0usize;
                for ch in channels {
                    if ch.channel < count && ch.channel < saved.len() {
                        saved[ch.channel] = NuvotonSavedChannel {
                            saved: true,
                            mode: ch.mode,
                            pwm_command: ch.pwm_command,
                            smartfan4: ch.smartfan4,
                        };
                        loaded += 1;
                    }
                }
                Ok(loaded)
            }
            (
                ChipControlBackup::Ite(saved),
                SavedSuperIoBackup::Ite {
                    chip,
                    hwm_base,
                    channels,
                },
            ) => {
                if chip != self.chip.slug() || *hwm_base != self.hwm_base {
                    return Err(PawnIoError::BackupMismatch(format!(
                        "{chip} @ 0x{hwm_base:04X} != {} @ 0x{:04X}",
                        self.chip.slug(),
                        self.hwm_base
                    )));
                }
                let mut loaded = 0usize;
                for ch in channels {
                    if ch.channel < count && ch.channel < saved.len() {
                        saved[ch.channel] = IteSavedChannel {
                            saved: true,
                            pwm_ctrl: ch.pwm_ctrl,
                            pwm_ext: ch.pwm_ext,
                            main_output_enabled: ch.main_output_enabled,
                            smart_guardian: ch.smart_guardian,
                        };
                        loaded += 1;
                    }
                }
                Ok(loaded)
            }
            _ => Err(PawnIoError::BackupMismatch(
                "vendor mismatch between controller and backup".to_string(),
            )),
        }
    }

    /// Programs a 4-point autonomous hardware fan curve and verifies every register via readback.
    /// Restores the original firmware registers on any mismatch and returns
    /// [`PawnIoError::HardwareCurveRejected`].
    pub fn set_hardware_curve(
        &mut self,
        channel: usize,
        curve: &HardwareFanCurve,
    ) -> Result<(), PawnIoError> {
        let idx = self.validate_channel(channel)?;
        let _lock = self.bus.lock_hardware()?;
        self.ensure_channel_backup_locked(idx)?;

        let crit_temp = curve.critical_temp_c.clamp(60, 85);
        let hyst = curve.hysteresis_c.clamp(1, 7);

        let mut safe_points = [(0u8, 0u8); 4];
        for (i, &(raw_t, raw_d)) in curve.points.iter().enumerate() {
            let mut t = raw_t.clamp(20, crit_temp);
            if i > 0 {
                t = t.max(safe_points[i - 1].0);
            }
            let mut d = apply_safety_guardrails(raw_d, f32::from(t), curve.is_cpu_or_pump);
            if i > 0 {
                d = d.max(safe_points[i - 1].1);
            }
            safe_points[i] = (t, d);
        }

        if self.chip.is_nuvoton() {
            let bank = nuvoton_channel_bank_base(idx);
            let (orig_mode, orig_crit_pwm_enable, orig_crit_tol) = match &self.backup {
                ChipControlBackup::Nuvoton(saved) => (
                    saved[idx].mode,
                    saved[idx]
                        .smartfan4
                        .map(|sf4| sf4.critical_pwm_enable)
                        .unwrap_or(0),
                    saved[idx]
                        .smartfan4
                        .map(|sf4| sf4.critical_temp_tolerance)
                        .unwrap_or(0),
                ),
                ChipControlBackup::Ite(_) => (0, 0, 0),
            };
            // FAN_CTRL_MODE sits in bits [7:4] (SmartFan IV = 0x40); preserve bits [3:0].
            let target_mode = (orig_mode & 0x0F) | NUVOTON_MODE_SMARTFAN4_BITS;
            // Clear CRITICAL_PWM_ENABLE bit 0 so >= critical_temp forces 100% duty.
            let target_crit_pwm_enable = orig_crit_pwm_enable & !0x01;
            // CRITICAL_TEMP_TOLERANCE occupies bits [2:0].
            let target_crit_tol = (orig_crit_tol & 0xF8) | (hyst & 0x07);

            let mut expected_temps = [0u8; 4];
            let mut expected_pwms = [0u8; 4];
            for i in 0..4 {
                expected_temps[i] = safe_points[i].0;
                expected_pwms[i] = duty_percent_to_pwm_byte(f64::from(safe_points[i].1))?;
            }

            let write_res: Result<(), PawnIoError> = (|| {
                for (i, &off) in NUVOTON_SF4_TEMP_OFFSETS.iter().enumerate() {
                    Self::write_nuvoton_hwm_raw(
                        &mut self.bus,
                        self.hwm_base,
                        bank | off,
                        expected_temps[i],
                    )?;
                }
                for (i, &off) in NUVOTON_SF4_PWM_OFFSETS.iter().enumerate() {
                    Self::write_nuvoton_hwm_raw(
                        &mut self.bus,
                        self.hwm_base,
                        bank | off,
                        expected_pwms[i],
                    )?;
                }
                Self::write_nuvoton_hwm_raw(
                    &mut self.bus,
                    self.hwm_base,
                    bank | NUVOTON_SF4_CRIT_TEMP_OFFSET,
                    crit_temp,
                )?;
                Self::write_nuvoton_hwm_raw(
                    &mut self.bus,
                    self.hwm_base,
                    bank | NUVOTON_SF4_CRIT_PWM_ENABLE_OFFSET,
                    target_crit_pwm_enable,
                )?;
                Self::write_nuvoton_hwm_raw(
                    &mut self.bus,
                    self.hwm_base,
                    bank | NUVOTON_SF4_CRIT_TOL_OFFSET,
                    target_crit_tol,
                )?;
                Self::write_nuvoton_hwm_raw(
                    &mut self.bus,
                    self.hwm_base,
                    NUVOTON_PWM_MODE_REGS[idx],
                    target_mode,
                )?;

                let rb_mode = Self::read_nuvoton_hwm_raw(
                    &mut self.bus,
                    self.hwm_base,
                    NUVOTON_PWM_MODE_REGS[idx],
                )?;
                if (rb_mode & 0xF0) != NUVOTON_MODE_SMARTFAN4_BITS {
                    return Err(PawnIoError::HardwareCurveRejected(format!(
                        "SmartFan IV mode readback 0x{rb_mode:02X} on channel {idx}"
                    )));
                }
                for (i, &off) in NUVOTON_SF4_TEMP_OFFSETS.iter().enumerate() {
                    let rb = Self::read_nuvoton_hwm_raw(&mut self.bus, self.hwm_base, bank | off)?;
                    if rb != expected_temps[i] {
                        return Err(PawnIoError::HardwareCurveRejected(format!(
                            "T{} readback {rb} != {} on channel {idx}",
                            i + 1,
                            expected_temps[i]
                        )));
                    }
                }
                for (i, &off) in NUVOTON_SF4_PWM_OFFSETS.iter().enumerate() {
                    let rb = Self::read_nuvoton_hwm_raw(&mut self.bus, self.hwm_base, bank | off)?;
                    if rb != expected_pwms[i] {
                        return Err(PawnIoError::HardwareCurveRejected(format!(
                            "PWM{} readback {rb} != {} on channel {idx}",
                            i + 1,
                            expected_pwms[i]
                        )));
                    }
                }
                let rb_crit = Self::read_nuvoton_hwm_raw(
                    &mut self.bus,
                    self.hwm_base,
                    bank | NUVOTON_SF4_CRIT_TEMP_OFFSET,
                )?;
                if rb_crit != crit_temp {
                    return Err(PawnIoError::HardwareCurveRejected(format!(
                        "critical temp readback {rb_crit} != {crit_temp} on channel {idx}"
                    )));
                }
                let rb_crit_pwm_en = Self::read_nuvoton_hwm_raw(
                    &mut self.bus,
                    self.hwm_base,
                    bank | NUVOTON_SF4_CRIT_PWM_ENABLE_OFFSET,
                )?;
                if (rb_crit_pwm_en & 0x01) != 0 {
                    return Err(PawnIoError::HardwareCurveRejected(format!(
                        "CRITICAL_PWM_ENABLE readback 0x{rb_crit_pwm_en:02X} on channel {idx}"
                    )));
                }
                Ok(())
            })();

            if let Err(err) = write_res {
                let _ = self.restore_channel_locked(idx);
                return Err(err);
            }
        } else {
            let entry = match &self.backup {
                ChipControlBackup::Ite(saved) => saved[idx],
                ChipControlBackup::Nuvoton(_) => unreachable!(),
            };
            // Require SmartGuardian already enabled (bit 7 == 1) so sensor bits [1:0] are valid.
            if (entry.pwm_ctrl & 0x80) == 0 {
                return Err(PawnIoError::HardwareCurveRejected(format!(
                    "SmartGuardian disabled in firmware (pwm_ctrl=0x{:02X}) on channel {idx}",
                    entry.pwm_ctrl
                )));
            }
            let base = ITE_SG_BASE_REGS[idx];
            let temp_start = safe_points[0].0.clamp(20, crit_temp.saturating_sub(1));
            let temp_full = safe_points[3]
                .0
                .max(temp_start.saturating_add(1))
                .min(crit_temp);
            let mut start_duty = apply_safety_guardrails(
                safe_points[0].1,
                f32::from(temp_start),
                curve.is_cpu_or_pump,
            );
            if curve.is_cpu_or_pump {
                start_duty = start_duty.max(CPU_PUMP_IDLE_MIN_DUTY_PCT);
            }
            let start_pwm = duty_percent_to_pwm_byte(f64::from(start_duty))?;
            let temp_off = if curve.is_cpu_or_pump || start_duty > 0 {
                0
            } else {
                temp_start.saturating_sub(hyst).max(1)
            };
            // ITE SmartGuardian slope at base + 4 uses Q4.3 eighths of PWM/C with bit 7 smoothing.
            let pwm_delta = 255u16.saturating_sub(u16::from(start_pwm));
            let temp_delta = u16::from(temp_full.saturating_sub(temp_start).max(1));
            let slope_eighths = ((pwm_delta * 8 + temp_delta / 2) / temp_delta).clamp(1, 127) as u8;
            let ctrl_slope = 0x80 | slope_eighths;
            let orig_delta = entry.smart_guardian.map(|sg| sg.delta_temp).unwrap_or(0);
            let target_delta = (orig_delta & 0xE0) | (hyst & 0x1F);
            let target_ctrl = 0x80 | (entry.pwm_ctrl & 0x03);

            let write_res: Result<(), PawnIoError> = (|| {
                if idx < 3 && !entry.main_output_enabled {
                    let main_ctrl = Self::read_ite_hwm_raw(
                        &mut self.bus,
                        self.hwm_base,
                        ITE_FAN_MAIN_CTRL_REG,
                    )?;
                    Self::write_ite_hwm_raw(
                        &mut self.bus,
                        self.hwm_base,
                        ITE_FAN_MAIN_CTRL_REG,
                        main_ctrl | (1 << idx),
                    )?;
                }
                Self::write_ite_hwm_raw(
                    &mut self.bus,
                    self.hwm_base,
                    base + ITE_SG_TEMP_OFF_OFFSET,
                    temp_off,
                )?;
                Self::write_ite_hwm_raw(
                    &mut self.bus,
                    self.hwm_base,
                    base + ITE_SG_TEMP_START_OFFSET,
                    temp_start,
                )?;
                Self::write_ite_hwm_raw(
                    &mut self.bus,
                    self.hwm_base,
                    base + ITE_SG_TEMP_FULL_OFFSET,
                    temp_full,
                )?;
                Self::write_ite_hwm_raw(
                    &mut self.bus,
                    self.hwm_base,
                    base + ITE_SG_START_PWM_OFFSET,
                    start_pwm,
                )?;
                Self::write_ite_hwm_raw(
                    &mut self.bus,
                    self.hwm_base,
                    base + ITE_SG_CTRL_SLOPE_OFFSET,
                    ctrl_slope,
                )?;
                Self::write_ite_hwm_raw(
                    &mut self.bus,
                    self.hwm_base,
                    base + ITE_SG_DELTA_OFFSET,
                    target_delta,
                )?;
                Self::write_ite_hwm_raw(
                    &mut self.bus,
                    self.hwm_base,
                    ITE_PWM_CTRL_REGS[idx],
                    target_ctrl,
                )?;

                let rb_ctrl =
                    Self::read_ite_hwm_raw(&mut self.bus, self.hwm_base, ITE_PWM_CTRL_REGS[idx])?;
                if rb_ctrl != target_ctrl {
                    return Err(PawnIoError::HardwareCurveRejected(format!(
                        "SmartGuardian ctrl readback 0x{rb_ctrl:02X} != 0x{target_ctrl:02X} on channel {idx}"
                    )));
                }
                let checks = [
                    ("temp_off", ITE_SG_TEMP_OFF_OFFSET, temp_off),
                    ("temp_start", ITE_SG_TEMP_START_OFFSET, temp_start),
                    ("temp_full", ITE_SG_TEMP_FULL_OFFSET, temp_full),
                    ("start_pwm", ITE_SG_START_PWM_OFFSET, start_pwm),
                    ("ctrl_slope", ITE_SG_CTRL_SLOPE_OFFSET, ctrl_slope),
                    ("delta_temp", ITE_SG_DELTA_OFFSET, target_delta),
                ];
                for (name, offset, expected) in checks {
                    let rb = Self::read_ite_hwm_raw(&mut self.bus, self.hwm_base, base + offset)?;
                    if rb != expected {
                        return Err(PawnIoError::HardwareCurveRejected(format!(
                            "SmartGuardian {name} readback 0x{rb:02X} != 0x{expected:02X} on channel {idx}"
                        )));
                    }
                }
                Ok(())
            })();

            if let Err(err) = write_res {
                let _ = self.restore_channel_locked(idx);
                return Err(err);
            }
        }

        Ok(())
    }

    /// Switches `channel` to manual mode after saving firmware state and writes duty (`0..=100`).
    pub fn set_control(&mut self, channel: usize, duty_percent: f64) -> Result<(), PawnIoError> {
        let idx = self.validate_channel(channel)?;
        let pwm_byte = duty_percent_to_pwm_byte(duty_percent)?;

        let _lock = self.bus.lock_hardware()?;
        self.ensure_channel_backup_locked(idx)?;

        match &self.backup {
            ChipControlBackup::Nuvoton(saved) => {
                let target_mode = (saved[idx].mode & 0x0F) | NUVOTON_MODE_MANUAL_BITS;
                Self::write_nuvoton_hwm_raw(
                    &mut self.bus,
                    self.hwm_base,
                    NUVOTON_PWM_MODE_REGS[idx],
                    target_mode,
                )?;
                Self::write_nuvoton_hwm_raw(
                    &mut self.bus,
                    self.hwm_base,
                    NUVOTON_PWM_CMD_REGS[idx],
                    pwm_byte,
                )?;
            }
            ChipControlBackup::Ite(saved) => {
                let entry = saved[idx];
                if idx < 3 && !entry.main_output_enabled {
                    let main_ctrl = Self::read_ite_hwm_raw(
                        &mut self.bus,
                        self.hwm_base,
                        ITE_FAN_MAIN_CTRL_REG,
                    )?;
                    Self::write_ite_hwm_raw(
                        &mut self.bus,
                        self.hwm_base,
                        ITE_FAN_MAIN_CTRL_REG,
                        main_ctrl | (1 << idx),
                    )?;
                }
                Self::write_ite_hwm_raw(
                    &mut self.bus,
                    self.hwm_base,
                    ITE_PWM_CTRL_REGS[idx],
                    entry.pwm_ctrl & 0x7F,
                )?;
                Self::write_ite_hwm_raw(
                    &mut self.bus,
                    self.hwm_base,
                    ITE_PWM_EXT_REGS[idx],
                    pwm_byte,
                )?;
            }
        }
        Ok(())
    }

    /// Restores the saved firmware mode and registers for `channel`.
    pub fn reset_control(&mut self, channel: usize) -> Result<(), PawnIoError> {
        let idx = self.validate_channel(channel)?;
        let _lock = self.bus.lock_hardware()?;
        self.restore_channel_locked(idx)
    }

    /// Restores all overridden channels to their saved firmware state.
    pub fn reset_all(&mut self) -> Result<(), PawnIoError> {
        let _lock = self.bus.lock_hardware()?;
        let count = self.chip.control_count();
        let mut first_err = None;
        for idx in 0..count {
            if let Err(err) = self.restore_channel_locked(idx) {
                if first_err.is_none() {
                    first_err = Some(err);
                }
            }
        }
        match first_err {
            Some(err) => Err(err),
            None => Ok(()),
        }
    }

    fn restore_channel_locked(&mut self, idx: usize) -> Result<(), PawnIoError> {
        match &mut self.backup {
            ChipControlBackup::Nuvoton(saved) => {
                if !saved[idx].saved {
                    return Ok(());
                }
                let entry = saved[idx];
                if let Some(sf4) = entry.smartfan4 {
                    let bank = nuvoton_channel_bank_base(idx);
                    for (i, &off) in NUVOTON_SF4_TEMP_OFFSETS.iter().enumerate() {
                        Self::write_nuvoton_hwm_raw(
                            &mut self.bus,
                            self.hwm_base,
                            bank | off,
                            sf4.temps[i],
                        )?;
                    }
                    for (i, &off) in NUVOTON_SF4_PWM_OFFSETS.iter().enumerate() {
                        Self::write_nuvoton_hwm_raw(
                            &mut self.bus,
                            self.hwm_base,
                            bank | off,
                            sf4.pwms[i],
                        )?;
                    }
                    Self::write_nuvoton_hwm_raw(
                        &mut self.bus,
                        self.hwm_base,
                        bank | NUVOTON_SF4_CRIT_TEMP_OFFSET,
                        sf4.critical_temp,
                    )?;
                    Self::write_nuvoton_hwm_raw(
                        &mut self.bus,
                        self.hwm_base,
                        bank | NUVOTON_SF4_CRIT_PWM_ENABLE_OFFSET,
                        sf4.critical_pwm_enable,
                    )?;
                    Self::write_nuvoton_hwm_raw(
                        &mut self.bus,
                        self.hwm_base,
                        bank | NUVOTON_SF4_CRIT_TOL_OFFSET,
                        sf4.critical_temp_tolerance,
                    )?;
                    Self::write_nuvoton_hwm_raw(
                        &mut self.bus,
                        self.hwm_base,
                        bank | NUVOTON_SF4_STEP_UP_OFFSET,
                        sf4.step_up_time,
                    )?;
                    Self::write_nuvoton_hwm_raw(
                        &mut self.bus,
                        self.hwm_base,
                        bank | NUVOTON_SF4_STEP_DOWN_OFFSET,
                        sf4.step_down_time,
                    )?;
                }
                Self::write_nuvoton_hwm_raw(
                    &mut self.bus,
                    self.hwm_base,
                    NUVOTON_PWM_MODE_REGS[idx],
                    entry.mode,
                )?;
                Self::write_nuvoton_hwm_raw(
                    &mut self.bus,
                    self.hwm_base,
                    NUVOTON_PWM_CMD_REGS[idx],
                    entry.pwm_command,
                )?;
                saved[idx].saved = false;
            }
            ChipControlBackup::Ite(saved) => {
                if !saved[idx].saved {
                    return Ok(());
                }
                let entry = saved[idx];
                if let Some(sg) = entry.smart_guardian {
                    let base = ITE_SG_BASE_REGS[idx];
                    Self::write_ite_hwm_raw(
                        &mut self.bus,
                        self.hwm_base,
                        base + ITE_SG_TEMP_OFF_OFFSET,
                        sg.temp_off,
                    )?;
                    Self::write_ite_hwm_raw(
                        &mut self.bus,
                        self.hwm_base,
                        base + ITE_SG_TEMP_START_OFFSET,
                        sg.temp_start,
                    )?;
                    Self::write_ite_hwm_raw(
                        &mut self.bus,
                        self.hwm_base,
                        base + ITE_SG_TEMP_FULL_OFFSET,
                        sg.temp_full,
                    )?;
                    Self::write_ite_hwm_raw(
                        &mut self.bus,
                        self.hwm_base,
                        base + ITE_SG_START_PWM_OFFSET,
                        sg.start_pwm,
                    )?;
                    Self::write_ite_hwm_raw(
                        &mut self.bus,
                        self.hwm_base,
                        base + ITE_SG_CTRL_SLOPE_OFFSET,
                        sg.ctrl_slope,
                    )?;
                    Self::write_ite_hwm_raw(
                        &mut self.bus,
                        self.hwm_base,
                        base + ITE_SG_DELTA_OFFSET,
                        sg.delta_temp,
                    )?;
                } else {
                    Self::write_ite_hwm_raw(
                        &mut self.bus,
                        self.hwm_base,
                        ITE_PWM_EXT_REGS[idx],
                        entry.pwm_ext,
                    )?;
                }
                if idx < 3 {
                    let main_ctrl = Self::read_ite_hwm_raw(
                        &mut self.bus,
                        self.hwm_base,
                        ITE_FAN_MAIN_CTRL_REG,
                    )?;
                    let is_enabled = (main_ctrl & (1 << idx)) != 0;
                    if is_enabled != entry.main_output_enabled {
                        Self::write_ite_hwm_raw(
                            &mut self.bus,
                            self.hwm_base,
                            ITE_FAN_MAIN_CTRL_REG,
                            main_ctrl ^ (1 << idx),
                        )?;
                    }
                }
                Self::write_ite_hwm_raw(
                    &mut self.bus,
                    self.hwm_base,
                    ITE_PWM_CTRL_REGS[idx],
                    entry.pwm_ctrl,
                )?;
                saved[idx].saved = false;
            }
        }
        Ok(())
    }
}

impl<B: SuperIoBus> Drop for SuperIoFanController<B> {
    fn drop(&mut self) {
        let _ = self.reset_all();
    }
}

struct ProbedController {
    chip: SuperIoChip,
    hwm_base: u16,
    ite_fans_disabled: [bool; 6],
    backup: ChipControlBackup,
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::collections::{HashMap, HashSet};

    #[derive(Debug, Clone, Copy, PartialEq, Eq)]
    enum MockVendor {
        Nuvoton,
        Ite,
    }

    struct MockSuperIoBus {
        vendor: MockVendor,
        expected_slot: u8,
        chip_id: u16,
        hwm_base: u16,
        in_config: bool,
        selected_ldn: u8,
        selected_sio_reg: u8,
        sio_regs: HashMap<u8, u8>,
        hwm_bank: u8,
        hwm_reg: u8,
        hwm_regs: HashMap<u16, u8>,
        locked_hwm_regs: HashSet<u16>,
        ite_key_step: usize,
        active_slot: Option<u8>,
        exit_count: usize,
        mirror_pwm_cmd_to_out: Vec<(u16, u16)>,
    }

    impl MockSuperIoBus {
        fn nuvoton(slot: u8, chip_id: u16, hwm_base: u16) -> Self {
            let mut hwm_regs = HashMap::new();
            hwm_regs.insert(NUVOTON_VENDOR_HIGH_REG, (NUVOTON_VENDOR_ID >> 8) as u8);
            hwm_regs.insert(u16::from(NUVOTON_VENDOR_LOW_REG), NUVOTON_VENDOR_ID as u8);

            let mut sio_regs = HashMap::new();
            sio_regs.insert(REG_NUVOTON_IO_LOCK, 0x10);

            Self {
                vendor: MockVendor::Nuvoton,
                expected_slot: slot,
                chip_id,
                hwm_base,
                in_config: false,
                selected_ldn: 0,
                selected_sio_reg: 0,
                sio_regs,
                hwm_bank: 0,
                hwm_reg: 0,
                hwm_regs,
                locked_hwm_regs: HashSet::new(),
                ite_key_step: 0,
                active_slot: None,
                exit_count: 0,
                mirror_pwm_cmd_to_out: Vec::new(),
            }
        }

        fn ite(slot: u8, chip_id: u16, hwm_base: u16) -> Self {
            let mut hwm_regs = HashMap::new();
            hwm_regs.insert(u16::from(ITE_VENDOR_ID_REG), 0x90);
            hwm_regs.insert(u16::from(ITE_CONFIG_REG), 0x10);
            hwm_regs.insert(u16::from(ITE_TACH_16BIT_REG), 0x3F);

            Self {
                vendor: MockVendor::Ite,
                expected_slot: slot,
                chip_id,
                hwm_base,
                in_config: false,
                selected_ldn: 0,
                selected_sio_reg: 0,
                sio_regs: HashMap::new(),
                hwm_bank: 0,
                hwm_reg: 0,
                hwm_regs,
                locked_hwm_regs: HashSet::new(),
                ite_key_step: 0,
                active_slot: None,
                exit_count: 0,
                mirror_pwm_cmd_to_out: Vec::new(),
            }
        }

        fn reg_port(&self) -> u16 {
            if self.expected_slot == 0 {
                0x2E
            } else {
                0x4E
            }
        }
    }

    impl SuperIoBus for MockSuperIoBus {
        fn enter_config(&mut self, slot: u8) -> bool {
            self.active_slot = Some(slot);
            self.in_config = false;
            self.ite_key_step = 0;
            if slot == self.expected_slot && self.vendor == MockVendor::Nuvoton {
                self.in_config = true;
            }
            true
        }

        fn exit_config(&mut self, slot: u8) {
            if self.active_slot == Some(slot) && self.in_config {
                self.in_config = false;
                self.exit_count += 1;
            }
        }

        fn read_chip_id(&mut self) -> Result<u16, PawnIoError> {
            if self.active_slot == Some(self.expected_slot) && self.in_config {
                Ok(self.chip_id)
            } else {
                Ok(0xFFFF)
            }
        }

        fn select_ldn(&mut self, ldn: u8) -> Result<(), PawnIoError> {
            self.selected_ldn = ldn;
            Ok(())
        }

        fn read_bar_word(&mut self, reg: u8) -> Result<u16, PawnIoError> {
            if !self.in_config || reg != REG_BASE_ADDRESS {
                return Ok(0xFFFF);
            }
            let expected_ldn = match self.vendor {
                MockVendor::Nuvoton => LDN_NUVOTON_HWM,
                MockVendor::Ite => LDN_ITE_EC,
            };
            if self.selected_ldn == expected_ldn {
                Ok(self.hwm_base)
            } else {
                Ok(0)
            }
        }

        fn inb(&mut self, port: u16) -> Result<u8, PawnIoError> {
            let reg_port = self.reg_port();
            if port == reg_port + 1
                && self.active_slot == Some(self.expected_slot)
                && self.in_config
            {
                return Ok(*self.sio_regs.get(&self.selected_sio_reg).unwrap_or(&0));
            }
            if port == self.hwm_base + HWM_DATA_OFFSET {
                let key = match self.vendor {
                    MockVendor::Nuvoton => {
                        (u16::from(self.hwm_bank) << 8) | u16::from(self.hwm_reg)
                    }
                    MockVendor::Ite => u16::from(self.hwm_reg),
                };
                return Ok(*self.hwm_regs.get(&key).unwrap_or(&0));
            }
            Ok(0xFF)
        }

        fn outb(&mut self, port: u16, val: u8) -> Result<(), PawnIoError> {
            let reg_port = self.reg_port();
            if self.active_slot == Some(self.expected_slot) && port == reg_port {
                if self.vendor == MockVendor::Ite {
                    let last = if reg_port == 0x4E { 0xAA } else { 0x55 };
                    self.ite_key_step = match (self.ite_key_step, val) {
                        (0, 0x87) => 1,
                        (1, 0x01) => 2,
                        (2, 0x55) => 3,
                        (3, b) if b == last => {
                            self.in_config = true;
                            0
                        }
                        (_, 0x87) => 1,
                        _ => 0,
                    };
                }
                if self.in_config {
                    self.selected_sio_reg = val;
                }
                return Ok(());
            }
            if self.active_slot == Some(self.expected_slot)
                && port == reg_port + 1
                && self.in_config
            {
                self.sio_regs.insert(self.selected_sio_reg, val);
                return Ok(());
            }
            if port == self.hwm_base + HWM_ADDRESS_OFFSET {
                self.hwm_reg = val;
                return Ok(());
            }
            if port == self.hwm_base + HWM_DATA_OFFSET {
                if self.vendor == MockVendor::Nuvoton && self.hwm_reg == NUVOTON_BANK_SELECT_REG {
                    self.hwm_bank = val;
                } else {
                    let key = match self.vendor {
                        MockVendor::Nuvoton => {
                            (u16::from(self.hwm_bank) << 8) | u16::from(self.hwm_reg)
                        }
                        MockVendor::Ite => u16::from(self.hwm_reg),
                    };
                    if !self.locked_hwm_regs.contains(&key) {
                        self.hwm_regs.insert(key, val);
                        for &(cmd_reg, out_reg) in &self.mirror_pwm_cmd_to_out {
                            if key == cmd_reg {
                                self.hwm_regs.insert(out_reg, val);
                            }
                        }
                    }
                }
                return Ok(());
            }
            Ok(())
        }
    }

    #[test]
    fn decodes_nuvoton_and_ite_rpm_counts() {
        let rpm = decode_nuvoton_rpm(35, 5).unwrap();
        assert!((rpm - 1200.0).abs() < 1e-6);
        assert_eq!(decode_nuvoton_rpm(0xFF, 0xFF), Some(0.0));
        assert_eq!(decode_nuvoton_rpm(0, 5), None);

        let ite_rpm = decode_ite_16bit_rpm((500u16 & 0xFF) as u8, (500u16 >> 8) as u8).unwrap();
        assert!((ite_rpm - 1350.0).abs() < 1e-6);
        assert_eq!(decode_ite_16bit_rpm(0xFF, 0xFF), Some(0.0));
        assert_eq!(decode_ite_16bit_rpm(0x10, 0x00), None);
    }

    #[test]
    fn nuvoton_probe_reads_snapshot_clamps_duty_and_restores_mode() {
        let mut bus = MockSuperIoBus::nuvoton(0, 0xD802, 0x0290);
        bus.hwm_regs.insert(NUVOTON_FAN_COUNT_REGS[0], 35);
        bus.hwm_regs.insert(NUVOTON_FAN_COUNT_REGS[0] + 1, 5);
        bus.hwm_regs.insert(NUVOTON_FAN_COUNT_REGS[1], 0xFF);
        bus.hwm_regs.insert(NUVOTON_FAN_COUNT_REGS[1] + 1, 0x1F);
        bus.hwm_regs.insert(NUVOTON_PWM_OUT_REGS_NEW[0], 128);
        bus.hwm_regs.insert(NUVOTON_PWM_MODE_REGS[0], 0x44);
        bus.hwm_regs.insert(NUVOTON_PWM_CMD_REGS[0], 0x66);
        bus.hwm_regs.insert(NUVOTON_PWM_MODE_REGS[1], 0x12);
        bus.hwm_regs.insert(NUVOTON_PWM_CMD_REGS[1], 0x55);
        bus.hwm_regs.insert(0x490, 34);
        bus.hwm_regs.insert(0x491, 48);
        bus.mirror_pwm_cmd_to_out
            .push((NUVOTON_PWM_CMD_REGS[0], NUVOTON_PWM_OUT_REGS_NEW[0]));

        let mut ctrl = SuperIoFanController::probe(bus)
            .expect("probe succeeds")
            .expect("NCT6799D detected");
        assert_eq!(ctrl.chip(), SuperIoChip::Nct6799D);
        assert_eq!(ctrl.hwm_base(), 0x0290);
        assert_eq!(ctrl.bus().sio_regs.get(&REG_NUVOTON_IO_LOCK), Some(&0x00));
        assert_eq!(ctrl.bus().exit_count, 1);

        let snap = ctrl.read_snapshot().expect("read snapshot");
        assert!((snap.fans[0].rpm.unwrap() - 1200.0).abs() < 0.01);
        assert_eq!(snap.fans[1].rpm, Some(0.0));
        assert!(snap.fans[0].duty_pct.is_some());
        assert_eq!(snap.temperatures[0].label, "System");
        assert_eq!(snap.temperatures[0].temperature_c, 34.0);

        ctrl.set_control(0, 140.0).expect("clamps high");
        assert_eq!(
            ctrl.bus().hwm_regs.get(&NUVOTON_PWM_MODE_REGS[0]),
            Some(&0x04)
        );
        assert_eq!(
            ctrl.bus().hwm_regs.get(&NUVOTON_PWM_CMD_REGS[0]),
            Some(&255)
        );

        ctrl.set_control(0, -15.0).expect("clamps low");
        assert_eq!(ctrl.bus().hwm_regs.get(&NUVOTON_PWM_CMD_REGS[0]), Some(&0));

        ctrl.set_control(1, 50.0).expect("sets channel 1");
        assert_eq!(
            ctrl.bus().hwm_regs.get(&NUVOTON_PWM_MODE_REGS[1]),
            Some(&0x02)
        );
        assert_eq!(
            ctrl.bus().hwm_regs.get(&NUVOTON_PWM_CMD_REGS[1]),
            Some(&128)
        );

        ctrl.reset_control(0).expect("reset channel 0");
        assert_eq!(
            ctrl.bus().hwm_regs.get(&NUVOTON_PWM_MODE_REGS[0]),
            Some(&0x44)
        );
        assert_eq!(
            ctrl.bus().hwm_regs.get(&NUVOTON_PWM_CMD_REGS[0]),
            Some(&0x66)
        );
        assert_eq!(
            ctrl.bus().hwm_regs.get(&NUVOTON_PWM_MODE_REGS[1]),
            Some(&0x02)
        );

        ctrl.reset_all().expect("reset all");
        assert_eq!(
            ctrl.bus().hwm_regs.get(&NUVOTON_PWM_MODE_REGS[1]),
            Some(&0x12)
        );
        assert_eq!(
            ctrl.bus().hwm_regs.get(&NUVOTON_PWM_CMD_REGS[1]),
            Some(&0x55)
        );
    }

    #[test]
    fn ite_probe_reads_snapshot_switches_to_manual_and_restores() {
        let mut bus = MockSuperIoBus::ite(0, 0x8686, 0x0A40);
        bus.hwm_regs
            .insert(u16::from(ITE_TACH_LOW_REGS[0]), (500u16 & 0xFF) as u8);
        bus.hwm_regs
            .insert(u16::from(ITE_TACH_HIGH_REGS[0]), (500u16 >> 8) as u8);
        bus.hwm_regs.insert(u16::from(ITE_PWM_CTRL_REGS[0]), 0x10);
        bus.hwm_regs.insert(u16::from(ITE_PWM_EXT_REGS[0]), 102);
        bus.hwm_regs.insert(u16::from(ITE_PWM_CTRL_REGS[1]), 0x85);
        bus.hwm_regs.insert(u16::from(ITE_PWM_EXT_REGS[1]), 0x33);
        bus.hwm_regs.insert(u16::from(ITE_FAN_MAIN_CTRL_REG), 0x01);
        bus.hwm_regs.insert(u16::from(ITE_TEMP_BASE_REG), 38);

        let mut ctrl = SuperIoFanController::probe(bus)
            .expect("probe succeeds")
            .expect("IT8686E detected");
        assert_eq!(ctrl.chip(), SuperIoChip::It8686E);

        let snap = ctrl.read_snapshot().expect("read ite snapshot");
        assert!((snap.fans[0].rpm.unwrap() - 1350.0).abs() < 0.01);
        assert_eq!(snap.fans[0].duty_pct, Some(40.0));
        assert_eq!(snap.fans[1].duty_pct, Some(20.0));

        ctrl.set_control(1, 75.0).expect("set ite control 1");
        assert_eq!(
            ctrl.bus().hwm_regs.get(&u16::from(ITE_PWM_CTRL_REGS[1])),
            Some(&0x05)
        );
        assert_eq!(
            ctrl.bus().hwm_regs.get(&u16::from(ITE_FAN_MAIN_CTRL_REG)),
            Some(&0x03)
        );
        assert_eq!(
            ctrl.bus().hwm_regs.get(&u16::from(ITE_PWM_EXT_REGS[1])),
            Some(&191)
        );

        ctrl.reset_all().expect("reset ite");
        assert_eq!(
            ctrl.bus().hwm_regs.get(&u16::from(ITE_PWM_CTRL_REGS[1])),
            Some(&0x85)
        );
        assert_eq!(
            ctrl.bus().hwm_regs.get(&u16::from(ITE_FAN_MAIN_CTRL_REG)),
            Some(&0x01)
        );
        assert_eq!(
            ctrl.bus().hwm_regs.get(&u16::from(ITE_PWM_EXT_REGS[1])),
            Some(&0x33)
        );
    }

    #[test]
    fn rejects_nan_and_out_of_range_channel() {
        let bus = MockSuperIoBus::nuvoton(0, 0xD451, 0x0290);
        let mut ctrl = SuperIoFanController::probe(bus).unwrap().unwrap();
        assert!(ctrl.set_control(0, f64::NAN).is_err());
        assert!(matches!(
            ctrl.set_control(99, 50.0),
            Err(PawnIoError::InvalidChannel { channel: 99 })
        ));
        assert!(matches!(
            ctrl.reset_control(99),
            Err(PawnIoError::InvalidChannel { channel: 99 })
        ));
    }

    #[test]
    fn drop_restores_original_pwm_mode_and_supports_slot1() {
        use std::cell::RefCell;
        use std::rc::Rc;

        let shared_mode = Rc::new(RefCell::new(0x40u8));
        let shared_cmd = Rc::new(RefCell::new(0x70u8));

        struct SharedDropBus {
            inner: MockSuperIoBus,
            mode_obs: Rc<RefCell<u8>>,
            cmd_obs: Rc<RefCell<u8>>,
        }

        impl SuperIoBus for SharedDropBus {
            fn enter_config(&mut self, slot: u8) -> bool {
                self.inner.enter_config(slot)
            }
            fn exit_config(&mut self, slot: u8) {
                self.inner.exit_config(slot)
            }
            fn read_chip_id(&mut self) -> Result<u16, PawnIoError> {
                self.inner.read_chip_id()
            }
            fn select_ldn(&mut self, ldn: u8) -> Result<(), PawnIoError> {
                self.inner.select_ldn(ldn)
            }
            fn read_bar_word(&mut self, reg: u8) -> Result<u16, PawnIoError> {
                self.inner.read_bar_word(reg)
            }
            fn inb(&mut self, port: u16) -> Result<u8, PawnIoError> {
                self.inner.inb(port)
            }
            fn outb(&mut self, port: u16, val: u8) -> Result<(), PawnIoError> {
                self.inner.outb(port, val)?;
                if let Some(&v) = self.inner.hwm_regs.get(&NUVOTON_PWM_MODE_REGS[0]) {
                    *self.mode_obs.borrow_mut() = v;
                }
                if let Some(&v) = self.inner.hwm_regs.get(&NUVOTON_PWM_CMD_REGS[0]) {
                    *self.cmd_obs.borrow_mut() = v;
                }
                Ok(())
            }
        }

        let mut inner = MockSuperIoBus::nuvoton(1, 0xC803, 0x0A20);
        inner.hwm_regs.insert(NUVOTON_PWM_MODE_REGS[0], 0x40);
        inner.hwm_regs.insert(NUVOTON_PWM_CMD_REGS[0], 0x70);

        {
            let mut ctrl = SuperIoFanController::probe(SharedDropBus {
                inner,
                mode_obs: Rc::clone(&shared_mode),
                cmd_obs: Rc::clone(&shared_cmd),
            })
            .unwrap()
            .expect("slot 1 NCT6791D detected");
            ctrl.set_control(0, 80.0).unwrap();
            assert_eq!(*shared_mode.borrow(), 0x00);
            assert_eq!(*shared_cmd.borrow(), 204);
        }

        assert_eq!(*shared_mode.borrow(), 0x40);
        assert_eq!(*shared_cmd.borrow(), 0x70);
    }

    #[test]
    fn fit_curve_to_hardware_enforces_monotonicity_cpu_floors_and_85c_100pct() {
        let low_points = vec![
            FanCurvePoint {
                temp_c: 30.0,
                duty_pct: 0,
            },
            FanCurvePoint {
                temp_c: 55.0,
                duty_pct: 10,
            },
            FanCurvePoint {
                temp_c: 75.0,
                duty_pct: 35,
            },
        ];
        let cpu_curve = fit_curve_to_hardware(&low_points, 3.0, true, None);
        assert_eq!(cpu_curve.critical_temp_c, 85);
        assert_eq!(cpu_curve.hysteresis_c, 3);
        assert!(cpu_curve.is_cpu_or_pump);
        assert!(cpu_curve.points[0].0 < cpu_curve.points[1].0);
        assert!(cpu_curve.points[1].0 < cpu_curve.points[2].0);
        assert!(cpu_curve.points[2].0 < cpu_curve.points[3].0);
        assert!(cpu_curve.points[0].1 >= 25);
        assert_eq!(cpu_curve.points[1].0, 50);
        assert!(cpu_curve.points[1].1 >= 30);
        assert_eq!(cpu_curve.points[3], (85, 100));

        let chassis_zero = vec![
            FanCurvePoint {
                temp_c: 35.0,
                duty_pct: 0,
            },
            FanCurvePoint {
                temp_c: 55.0,
                duty_pct: 0,
            },
            FanCurvePoint {
                temp_c: 70.0,
                duty_pct: 50,
            },
            FanCurvePoint {
                temp_c: 85.0,
                duty_pct: 100,
            },
        ];
        let chassis_curve = fit_curve_to_hardware(&chassis_zero, 4.0, false, Some(28));
        assert_eq!(chassis_curve.points[0].1, 0);
        assert!(chassis_curve
            .points
            .iter()
            .any(|&(t, d)| t == 60 && d >= 28));
        assert_eq!(chassis_curve.points[3], (85, 100));
    }

    #[test]
    fn nuvoton_smartfan4_writes_reads_back_backs_up_and_restores_exact_registers() {
        let mut bus = MockSuperIoBus::nuvoton(0, 0xD802, 0x0290);
        bus.hwm_regs.insert(0x102, 0x15);
        bus.hwm_regs.insert(0x109, 0x55);
        bus.hwm_regs.insert(0x106, 0x08);
        bus.hwm_regs.insert(0x107, 0x0A);
        bus.hwm_regs.insert(0x121, 40);
        bus.hwm_regs.insert(0x122, 55);
        bus.hwm_regs.insert(0x123, 70);
        bus.hwm_regs.insert(0x124, 82);
        bus.hwm_regs.insert(0x127, 80);
        bus.hwm_regs.insert(0x128, 120);
        bus.hwm_regs.insert(0x129, 180);
        bus.hwm_regs.insert(0x12A, 255);
        bus.hwm_regs.insert(0x135, 90);
        bus.hwm_regs.insert(0x136, 0x81);
        bus.hwm_regs.insert(0x138, 0xA2);

        let mut ctrl = SuperIoFanController::probe(bus).unwrap().unwrap();
        assert!(ctrl.supports_hardware_curve());

        let curve = HardwareFanCurve {
            points: [(35, 32), (50, 45), (68, 70), (85, 100)],
            critical_temp_c: 85,
            hysteresis_c: 4,
            is_cpu_or_pump: true,
        };
        let backup = ctrl.capture_channel_backup(0).expect("capture backup");
        ctrl.set_hardware_curve(0, &curve)
            .expect("SmartFan IV write + readback succeeds");

        let regs = &ctrl.bus().hwm_regs;
        assert_eq!(
            regs.get(&0x102),
            Some(&(NUVOTON_MODE_SMARTFAN4_BITS | 0x05))
        );
        assert_eq!(regs.get(&0x121), Some(&35));
        assert_eq!(regs.get(&0x122), Some(&50));
        assert_eq!(regs.get(&0x123), Some(&68));
        assert_eq!(regs.get(&0x124), Some(&85));
        assert_eq!(
            regs.get(&0x127),
            Some(&duty_percent_to_pwm_byte(32.0).unwrap())
        );
        assert_eq!(
            regs.get(&0x128),
            Some(&duty_percent_to_pwm_byte(45.0).unwrap())
        );
        assert_eq!(
            regs.get(&0x129),
            Some(&duty_percent_to_pwm_byte(70.0).unwrap())
        );
        assert_eq!(regs.get(&0x12A), Some(&255));
        assert_eq!(regs.get(&0x135), Some(&85));
        assert_eq!(regs.get(&0x136), Some(&0x80));
        assert_eq!(regs.get(&0x138), Some(&0xA4));

        ctrl.reset_all().expect("reset all");
        let regs = &ctrl.bus().hwm_regs;
        assert_eq!(regs.get(&0x102), Some(&0x15));
        assert_eq!(regs.get(&0x109), Some(&0x55));
        assert_eq!(regs.get(&0x121), Some(&40));
        assert_eq!(regs.get(&0x122), Some(&55));
        assert_eq!(regs.get(&0x123), Some(&70));
        assert_eq!(regs.get(&0x124), Some(&82));
        assert_eq!(regs.get(&0x127), Some(&80));
        assert_eq!(regs.get(&0x128), Some(&120));
        assert_eq!(regs.get(&0x129), Some(&180));
        assert_eq!(regs.get(&0x12A), Some(&255));
        assert_eq!(regs.get(&0x135), Some(&90));
        assert_eq!(regs.get(&0x136), Some(&0x81));
        assert_eq!(regs.get(&0x138), Some(&0xA2));
        assert_eq!(regs.get(&0x106), Some(&0x08));
        assert_eq!(regs.get(&0x107), Some(&0x0A));

        let json = serde_json::to_string(&backup).expect("serialize backup");
        let parsed: SavedSuperIoBackup = serde_json::from_str(&json).expect("deserialize");
        assert_eq!(parsed, backup);

        let legacy_json = r#"{"vendor":"nuvoton","chip":"nct6799d","hwm_base":656,"channels":[{"channel":0,"mode":4,"pwmCommand":85}]}"#;
        let legacy: SavedSuperIoBackup =
            serde_json::from_str(legacy_json).expect("legacy backup parses");
        match legacy {
            SavedSuperIoBackup::Nuvoton { channels, .. } => {
                assert_eq!(channels.len(), 1);
                assert!(channels[0].smartfan4.is_none());
            }
            _ => panic!("expected nuvoton backup"),
        }

        let legacy_sf4_json = r#"{"vendor":"nuvoton","chip":"nct6799d","hwm_base":656,"channels":[{"channel":0,"mode":68,"pwmCommand":85,"smartfan4":{"temps":[40,55,70,82],"pwms":[80,120,180,255],"criticalTemp":90,"criticalTempTolerance":162,"stepUpTime":8,"stepDownTime":10}}]}"#;
        let legacy_sf4: SavedSuperIoBackup =
            serde_json::from_str(legacy_sf4_json).expect("legacy sf4 parses");
        match legacy_sf4 {
            SavedSuperIoBackup::Nuvoton { channels, .. } => {
                assert_eq!(channels[0].smartfan4.unwrap().critical_pwm_enable, 0);
            }
            _ => panic!("expected nuvoton backup"),
        }
    }

    #[test]
    fn nuvoton_smartfan4_readback_mismatch_restores_originals_and_rejects() {
        let mut bus = MockSuperIoBus::nuvoton(0, 0xD802, 0x0290);
        bus.hwm_regs.insert(0x102, 0x14);
        bus.hwm_regs.insert(0x109, 0x66);
        bus.hwm_regs.insert(0x121, 42);
        bus.hwm_regs.insert(0x122, 58);
        bus.hwm_regs.insert(0x123, 72);
        bus.hwm_regs.insert(0x124, 84);
        bus.hwm_regs.insert(0x127, 90);
        bus.hwm_regs.insert(0x128, 130);
        bus.hwm_regs.insert(0x129, 190);
        bus.hwm_regs.insert(0x12A, 255);
        bus.hwm_regs.insert(0x135, 88);
        bus.hwm_regs.insert(0x136, 0x01);
        bus.hwm_regs.insert(0x138, 0x23);
        bus.locked_hwm_regs.insert(0x128);

        let mut ctrl = SuperIoFanController::probe(bus).unwrap().unwrap();
        let curve = HardwareFanCurve {
            points: [(35, 32), (50, 45), (68, 70), (85, 100)],
            critical_temp_c: 85,
            hysteresis_c: 3,
            is_cpu_or_pump: true,
        };
        let err = ctrl
            .set_hardware_curve(0, &curve)
            .expect_err("locked register must reject");
        assert!(matches!(err, PawnIoError::HardwareCurveRejected(_)));

        let regs = &ctrl.bus().hwm_regs;
        assert_eq!(regs.get(&0x102), Some(&0x14));
        assert_eq!(regs.get(&0x109), Some(&0x66));
        assert_eq!(regs.get(&0x121), Some(&42));
        assert_eq!(regs.get(&0x122), Some(&58));
        assert_eq!(regs.get(&0x123), Some(&72));
        assert_eq!(regs.get(&0x124), Some(&84));
        assert_eq!(regs.get(&0x127), Some(&90));
        assert_eq!(regs.get(&0x128), Some(&130));
        assert_eq!(regs.get(&0x135), Some(&88));
        assert_eq!(regs.get(&0x136), Some(&0x01));
        assert_eq!(regs.get(&0x138), Some(&0x23));

        let mut bus_crit_lock = MockSuperIoBus::nuvoton(0, 0xD802, 0x0290);
        bus_crit_lock.hwm_regs.insert(0x102, 0x14);
        bus_crit_lock.hwm_regs.insert(0x136, 0x01);
        bus_crit_lock.locked_hwm_regs.insert(0x136);
        let mut ctrl_crit = SuperIoFanController::probe(bus_crit_lock).unwrap().unwrap();
        let err_crit = ctrl_crit
            .set_hardware_curve(0, &curve)
            .expect_err("locked CRITICAL_PWM_ENABLE bit 0 must reject");
        assert!(matches!(err_crit, PawnIoError::HardwareCurveRejected(_)));
        assert_eq!(ctrl_crit.bus().hwm_regs.get(&0x102), Some(&0x14));
    }

    #[test]
    fn ite_smartguardian_computes_q43_slope_saves_delta_and_restores() {
        let mut bus = MockSuperIoBus::ite(0, 0x8686, 0x0A40);
        bus.hwm_regs.insert(u16::from(ITE_PWM_CTRL_REGS[0]), 0x82);
        bus.hwm_regs.insert(u16::from(ITE_FAN_MAIN_CTRL_REG), 0x01);
        bus.hwm_regs.insert(0x60, 20);
        bus.hwm_regs.insert(0x61, 35);
        bus.hwm_regs.insert(0x62, 75);
        bus.hwm_regs.insert(0x63, 70);
        bus.hwm_regs.insert(0x64, 0x84);
        bus.hwm_regs.insert(0x65, 0x62);

        let mut ctrl = SuperIoFanController::probe(bus).unwrap().unwrap();
        assert!(ctrl.supports_hardware_curve());

        let cpu_curve = HardwareFanCurve {
            points: [(35, 32), (50, 45), (70, 75), (85, 100)],
            critical_temp_c: 85,
            hysteresis_c: 3,
            is_cpu_or_pump: true,
        };
        let backup = ctrl.capture_channel_backup(0).expect("capture ite backup");
        ctrl.set_hardware_curve(0, &cpu_curve)
            .expect("ITE SmartGuardian write + readback succeeds");

        let regs = &ctrl.bus().hwm_regs;
        assert_eq!(regs.get(&u16::from(ITE_PWM_CTRL_REGS[0])), Some(&0x82));
        assert_eq!(regs.get(&0x60), Some(&0));
        assert_eq!(regs.get(&0x61), Some(&35));
        assert_eq!(regs.get(&0x62), Some(&85));
        assert_eq!(regs.get(&0x63), Some(&82));
        assert_eq!(regs.get(&0x64), Some(&0x9C));
        assert_eq!(regs.get(&0x65), Some(&0x63));

        ctrl.reset_all().expect("reset ite all");
        let regs = &ctrl.bus().hwm_regs;
        assert_eq!(regs.get(&u16::from(ITE_PWM_CTRL_REGS[0])), Some(&0x82));
        assert_eq!(regs.get(&0x60), Some(&20));
        assert_eq!(regs.get(&0x61), Some(&35));
        assert_eq!(regs.get(&0x62), Some(&75));
        assert_eq!(regs.get(&0x63), Some(&70));
        assert_eq!(regs.get(&0x64), Some(&0x84));
        assert_eq!(regs.get(&0x65), Some(&0x62));

        let json = serde_json::to_string(&backup).expect("serialize ite backup");
        let parsed: SavedSuperIoBackup = serde_json::from_str(&json).expect("deserialize ite");
        assert_eq!(parsed, backup);

        let legacy_ite_json = r#"{"vendor":"ite","chip":"it8686e","hwm_base":2624,"channels":[{"channel":0,"pwmCtrl":130,"pwmExt":70,"mainOutputEnabled":true,"smartGuardian":{"tempOff":20,"tempStart":35,"tempFull":75,"startPwm":70,"ctrlSlope":132}}]}"#;
        let legacy_ite: SavedSuperIoBackup =
            serde_json::from_str(legacy_ite_json).expect("legacy ite parses");
        match legacy_ite {
            SavedSuperIoBackup::Ite { channels, .. } => {
                assert_eq!(channels[0].smart_guardian.unwrap().delta_temp, 0);
            }
            _ => panic!("expected ite backup"),
        }
    }

    #[test]
    fn ite_smartguardian_rejects_without_mutating_when_bios_bit7_is_zero() {
        let mut bus = MockSuperIoBus::ite(0, 0x8686, 0x0A40);
        bus.hwm_regs.insert(u16::from(ITE_PWM_CTRL_REGS[0]), 0x12);
        bus.hwm_regs.insert(u16::from(ITE_FAN_MAIN_CTRL_REG), 0x01);
        bus.hwm_regs.insert(0x60, 20);
        bus.hwm_regs.insert(0x61, 35);
        bus.hwm_regs.insert(0x62, 75);
        bus.hwm_regs.insert(0x63, 70);
        bus.hwm_regs.insert(0x64, 0x84);
        bus.hwm_regs.insert(0x65, 0x42);

        let mut ctrl = SuperIoFanController::probe(bus).unwrap().unwrap();
        let cpu_curve = HardwareFanCurve {
            points: [(35, 32), (50, 45), (70, 75), (85, 100)],
            critical_temp_c: 85,
            hysteresis_c: 3,
            is_cpu_or_pump: true,
        };
        let err = ctrl
            .set_hardware_curve(0, &cpu_curve)
            .expect_err("must reject when BIOS bit 7 is 0");
        assert!(matches!(err, PawnIoError::HardwareCurveRejected(_)));

        let regs = &ctrl.bus().hwm_regs;
        assert_eq!(regs.get(&u16::from(ITE_PWM_CTRL_REGS[0])), Some(&0x12));
        assert_eq!(regs.get(&0x60), Some(&20));
        assert_eq!(regs.get(&0x61), Some(&35));
        assert_eq!(regs.get(&0x62), Some(&75));
        assert_eq!(regs.get(&0x63), Some(&70));
        assert_eq!(regs.get(&0x64), Some(&0x84));
        assert_eq!(regs.get(&0x65), Some(&0x42));
    }

    #[test]
    fn ite_smartguardian_readback_mismatch_restores_and_rejects() {
        let mut bus = MockSuperIoBus::ite(0, 0x8686, 0x0A40);
        bus.hwm_regs.insert(u16::from(ITE_PWM_CTRL_REGS[0]), 0x81);
        bus.hwm_regs.insert(u16::from(ITE_FAN_MAIN_CTRL_REG), 0x01);
        bus.hwm_regs.insert(0x60, 25);
        bus.hwm_regs.insert(0x61, 40);
        bus.hwm_regs.insert(0x62, 80);
        bus.hwm_regs.insert(0x63, 90);
        bus.hwm_regs.insert(0x64, 0x85);
        bus.hwm_regs.insert(0x65, 0x24);
        bus.locked_hwm_regs.insert(0x62);

        let mut ctrl = SuperIoFanController::probe(bus).unwrap().unwrap();
        let curve = HardwareFanCurve {
            points: [(35, 30), (50, 45), (70, 75), (85, 100)],
            critical_temp_c: 85,
            hysteresis_c: 3,
            is_cpu_or_pump: true,
        };
        let err = ctrl
            .set_hardware_curve(0, &curve)
            .expect_err("locked ITE reg must reject");
        assert!(matches!(err, PawnIoError::HardwareCurveRejected(_)));

        let regs = &ctrl.bus().hwm_regs;
        assert_eq!(regs.get(&u16::from(ITE_PWM_CTRL_REGS[0])), Some(&0x81));
        assert_eq!(regs.get(&0x60), Some(&25));
        assert_eq!(regs.get(&0x61), Some(&40));
        assert_eq!(regs.get(&0x62), Some(&80));
        assert_eq!(regs.get(&0x63), Some(&90));
        assert_eq!(regs.get(&0x64), Some(&0x85));
        assert_eq!(regs.get(&0x65), Some(&0x24));
    }

    #[test]
    fn loads_saved_backup_and_rejects_mismatched_chip_or_base() {
        let mut bus = MockSuperIoBus::nuvoton(0, 0xD802, 0x0290);
        bus.hwm_regs.insert(0x102, 0x15);
        bus.hwm_regs.insert(0x109, 0x55);
        let mut ctrl = SuperIoFanController::probe(bus).unwrap().unwrap();

        let backup = SavedSuperIoBackup::Nuvoton {
            chip: "nct6799d".to_string(),
            hwm_base: 0x0290,
            channels: vec![SavedNuvotonRegister {
                channel: 0,
                mode: 0x44,
                pwm_command: 0x77,
                smartfan4: None,
            }],
        };
        assert_eq!(ctrl.load_saved_backup(&backup).unwrap(), 1);
        ctrl.reset_all().unwrap();
        assert_eq!(ctrl.bus().hwm_regs.get(&0x102), Some(&0x44));
        assert_eq!(ctrl.bus().hwm_regs.get(&0x109), Some(&0x77));

        let wrong = SavedSuperIoBackup::Nuvoton {
            chip: "nct6798d".to_string(),
            hwm_base: 0x0290,
            channels: vec![],
        };
        assert!(matches!(
            ctrl.load_saved_backup(&wrong),
            Err(PawnIoError::BackupMismatch(_))
        ));
    }
}
