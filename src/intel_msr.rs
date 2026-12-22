//! Read-only Intel CPU MSR telemetry via `IntelMSR.bin` (`ioctl_read_msr`).

use crate::ioctl::PawnIoModule;
use crate::{round3, CpuTelemetry, PawnIoError};
use std::path::Path;
use std::time::Instant;

pub const MODULE_NAME: &str = "IntelMSR.bin";

pub const MSR_IA32_PERF_STATUS: u64 = 0x198;
pub const MSR_IA32_THERM_STATUS: u64 = 0x19C;
pub const MSR_IA32_TEMPERATURE_TARGET: u64 = 0x1A2;
pub const MSR_IA32_PACKAGE_THERM_STATUS: u64 = 0x1B1;
pub const MSR_RAPL_POWER_UNIT: u64 = 0x606;
pub const MSR_PKG_ENERGY_STATUS: u64 = 0x611;
pub const MSR_PP0_ENERGY_STATUS: u64 = 0x639;

const DEFAULT_TJMAX_C: f64 = 100.0;
const MIN_ENERGY_SAMPLE_SECS: f64 = 0.05;

/// Extracts `TjMax` (bits 23:16) from `MSR_IA32_TEMPERATURE_TARGET` (`0x1A2`).
/// Per Intel SDM Vol. 4, Digital Readout values are relative to `TargetTemperature`
/// (bits 23:16), not the `TCC Activation Offset` (bits 29:24).
pub fn decode_tjmax(msr_1a2: u64) -> f64 {
    let raw = ((msr_1a2 >> 16) & 0xFF) as u8;
    if raw == 0 {
        DEFAULT_TJMAX_C
    } else {
        f64::from(raw)
    }
}

/// Returns the maximum of package temperature (`0x1B1`) and local core temperature (`0x19C`).
pub fn resolve_intel_max_core_temp(
    pkg_temp: Option<f64>,
    local_core_temp: Option<f64>,
) -> Option<f64> {
    match (pkg_temp, local_core_temp) {
        (Some(pkg), Some(core)) => Some(pkg.max(core)),
        (Some(pkg), None) => Some(pkg),
        (None, Some(core)) => Some(core),
        (None, None) => None,
    }
}

/// Decodes `IA32_PACKAGE_THERM_STATUS` (`0x1B1`) or `IA32_THERM_STATUS` (`0x19C`).
/// Returns `Some((temperature_c, distance_to_tjmax_c))` when bit 31 (valid) is set.
pub fn decode_intel_pkg_temp(tjmax: f64, therm_status: u64) -> Option<(f64, f64)> {
    if (therm_status & (1u64 << 31)) == 0 {
        return None;
    }
    let delta = ((therm_status >> 16) & 0x7F) as f64;
    let temp = tjmax - delta;
    if !temp.is_finite() {
        return None;
    }
    Some((temp, delta))
}

/// Decodes the RAPL energy unit in Joules (`0.5 ^ ((v >> 8) & 0x1F)`) from
/// `MSR_RAPL_POWER_UNIT` (`0x606` Intel / `0xC001_0299` AMD).
pub fn decode_rapl_energy_unit(msr_rapl_unit: u64) -> f64 {
    let exponent = ((msr_rapl_unit >> 8) & 0x1F) as i32;
    0.5f64.powi(exponent)
}

/// Computes average power in Watts from two 32-bit RAPL energy counters,
/// handling unsigned 32-bit wraparound.
pub fn decode_rapl_watts(
    prev_raw: u64,
    curr_raw: u64,
    energy_unit: f64,
    elapsed_secs: f64,
) -> Option<f64> {
    if !elapsed_secs.is_finite()
        || elapsed_secs <= 0.0
        || !energy_unit.is_finite()
        || energy_unit <= 0.0
    {
        return None;
    }
    let prev = (prev_raw & 0xFFFF_FFFF) as u32;
    let curr = (curr_raw & 0xFFFF_FFFF) as u32;
    let delta = f64::from(curr.wrapping_sub(prev));
    let watts = (delta * energy_unit) / elapsed_secs;
    if watts.is_finite() && watts >= 0.0 {
        Some(watts)
    } else {
        None
    }
}

/// Decodes core voltage from `IA32_PERF_STATUS` (`0x198`, bits 47:32 / 8192.0).
pub fn decode_intel_vcore(msr_198: u64) -> Option<f64> {
    let raw = ((msr_198 >> 32) & 0xFFFF) as f64;
    let volts = raw / 8192.0;
    if volts.is_finite() && (0.2..=2.2).contains(&volts) {
        Some(volts)
    } else {
        None
    }
}

#[derive(Debug, Clone, Copy)]
pub(crate) struct EnergySample {
    pub raw: u64,
    pub at: Instant,
}

#[derive(Debug, Default)]
pub(crate) struct RaplTracker {
    pub energy_unit: Option<f64>,
    pub pkg_prev: Option<EnergySample>,
    pub core_prev: Option<EnergySample>,
}

impl RaplTracker {
    pub fn sample_energy<F>(slot: &mut Option<EnergySample>, unit: f64, read_fn: F) -> Option<f64>
    where
        F: FnOnce() -> Option<u64>,
    {
        let raw = read_fn()?;
        let now = Instant::now();
        let Some(prev) = *slot else {
            *slot = Some(EnergySample { raw, at: now });
            return None;
        };
        let elapsed = now.saturating_duration_since(prev.at).as_secs_f64();
        if elapsed < MIN_ENERGY_SAMPLE_SECS {
            return None;
        }
        *slot = Some(EnergySample { raw, at: now });
        decode_rapl_watts(prev.raw, raw, unit, elapsed)
    }
}

/// Stateful read-only Intel MSR telemetry reader backed by `IntelMSR.bin`.
pub struct IntelMsrReader {
    module: PawnIoModule,
    tjmax: Option<f64>,
    rapl: RaplTracker,
}

impl IntelMsrReader {
    /// Opens an `IntelMSR.bin` module from `path`.
    pub fn open_path(path: impl AsRef<Path>) -> Result<Self, PawnIoError> {
        let module = PawnIoModule::load_from_path(path)?;
        Ok(Self::from_module(module))
    }

    /// Opens an `IntelMSR.bin` module from `path` after verifying its SHA-256 digest.
    pub fn open_path_verified(
        path: impl AsRef<Path>,
        expected_sha256_hex: &str,
    ) -> Result<Self, PawnIoError> {
        let module = PawnIoModule::load_from_path_verified(path, expected_sha256_hex)?;
        Ok(Self::from_module(module))
    }

    /// Opens an `IntelMSR.bin` module from raw bytes.
    pub fn from_bytes(binary: &[u8]) -> Result<Self, PawnIoError> {
        let module = PawnIoModule::load_from_bytes(MODULE_NAME, binary)?;
        Ok(Self::from_module(module))
    }

    /// Opens an `IntelMSR.bin` module from raw bytes after verifying its SHA-256 digest.
    pub fn from_bytes_verified(
        binary: &[u8],
        expected_sha256_hex: &str,
    ) -> Result<Self, PawnIoError> {
        let module =
            PawnIoModule::load_from_bytes_verified(MODULE_NAME, binary, expected_sha256_hex)?;
        Ok(Self::from_module(module))
    }

    fn from_module(module: PawnIoModule) -> Self {
        let mut reader = Self {
            module,
            tjmax: None,
            rapl: RaplTracker::default(),
        };
        reader.prime_rapl();
        reader
    }

    fn read_msr(&self, msr: u64) -> Result<u64, PawnIoError> {
        let mut out = [0u64; 1];
        let count = self.module.execute("ioctl_read_msr", &[msr], &mut out)?;
        if count == 0 {
            return Err(PawnIoError::Protocol(format!(
                "MSR 0x{msr:X} read returned no data"
            )));
        }
        Ok(out[0])
    }

    fn resolve_tjmax(&mut self) -> f64 {
        if let Some(tjmax) = self.tjmax {
            return tjmax;
        }
        let tjmax = self
            .read_msr(MSR_IA32_TEMPERATURE_TARGET)
            .map(decode_tjmax)
            .unwrap_or(DEFAULT_TJMAX_C);
        self.tjmax = Some(tjmax);
        tjmax
    }

    fn resolve_energy_unit(&mut self) -> Option<f64> {
        if let Some(unit) = self.rapl.energy_unit {
            return Some(unit);
        }
        let raw = self.read_msr(MSR_RAPL_POWER_UNIT).ok()?;
        let unit = decode_rapl_energy_unit(raw);
        if unit.is_finite() && unit > 0.0 {
            self.rapl.energy_unit = Some(unit);
            Some(unit)
        } else {
            None
        }
    }

    fn prime_rapl(&mut self) {
        if self.resolve_energy_unit().is_some() {
            let now = Instant::now();
            if let Ok(raw) = self.read_msr(MSR_PKG_ENERGY_STATUS) {
                self.rapl.pkg_prev = Some(EnergySample { raw, at: now });
            }
            if let Ok(raw) = self.read_msr(MSR_PP0_ENERGY_STATUS) {
                self.rapl.core_prev = Some(EnergySample { raw, at: now });
            }
        }
    }

    /// Reads current CPU temperature, RAPL power (after >= 50 ms since the prior sample),
    /// and core voltage.
    pub fn read(&mut self) -> Result<CpuTelemetry, PawnIoError> {
        let mut telemetry = CpuTelemetry::default();
        let tjmax = self.resolve_tjmax();

        if let Ok(raw) = self.read_msr(MSR_IA32_PACKAGE_THERM_STATUS) {
            if let Some((temp, dist)) = decode_intel_pkg_temp(tjmax, raw) {
                telemetry.package_temp_c = Some(round3(temp));
                telemetry.tjmax_distance_c = Some(round3(dist));
            }
        }

        let local_core_temp = self
            .read_msr(MSR_IA32_THERM_STATUS)
            .ok()
            .and_then(|raw| decode_intel_pkg_temp(tjmax, raw))
            .map(|(temp, _)| temp);
        telemetry.max_core_temp_c =
            resolve_intel_max_core_temp(telemetry.package_temp_c, local_core_temp).map(round3);

        if let Some(unit) = self.resolve_energy_unit() {
            let module = &self.module;
            telemetry.package_power_w =
                RaplTracker::sample_energy(&mut self.rapl.pkg_prev, unit, || {
                    let mut out = [0u64; 1];
                    module
                        .execute("ioctl_read_msr", &[MSR_PKG_ENERGY_STATUS], &mut out)
                        .ok()
                        .filter(|&n| n > 0)
                        .map(|_| out[0])
                })
                .map(round3);

            telemetry.core_power_w =
                RaplTracker::sample_energy(&mut self.rapl.core_prev, unit, || {
                    let mut out = [0u64; 1];
                    module
                        .execute("ioctl_read_msr", &[MSR_PP0_ENERGY_STATUS], &mut out)
                        .ok()
                        .filter(|&n| n > 0)
                        .map(|_| out[0])
                })
                .map(round3);
        }

        if let Ok(raw) = self.read_msr(MSR_IA32_PERF_STATUS) {
            telemetry.core_voltage_v = decode_intel_vcore(raw).map(round3);
        }

        Ok(telemetry)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn decodes_tjmax_with_default_fallback() {
        assert_eq!(decode_tjmax(0), 100.0);
        assert_eq!(decode_tjmax(105u64 << 16), 105.0);
        assert_eq!(decode_tjmax((95u64 << 16) | 0x00FF), 95.0);
    }

    #[test]
    fn decodes_intel_package_temperature_and_distance() {
        assert_eq!(decode_intel_pkg_temp(100.0, 35u64 << 16), None);

        let raw = (1u64 << 31) | (35u64 << 16);
        assert_eq!(decode_intel_pkg_temp(100.0, raw), Some((65.0, 35.0)));

        let throttled = 1u64 << 31;
        assert_eq!(decode_intel_pkg_temp(105.0, throttled), Some((105.0, 0.0)));
    }

    #[test]
    fn decodes_rapl_watts_with_32bit_wraparound() {
        let unit = decode_rapl_energy_unit(14u64 << 8);
        assert!((unit - 0.5f64.powi(14)).abs() < 1e-12);

        let w = decode_rapl_watts(1_000, 1_639_400, unit, 2.0).unwrap();
        assert!((w - 50.0).abs() < 1e-6);

        let w_wrap =
            decode_rapl_watts(0xDEAD_0000_FFFF_FF00, 0xBEEF_0000_0000_0300, 0.0625, 2.0).unwrap();
        assert!((w_wrap - (1024.0 * 0.0625 / 2.0)).abs() < 1e-9);

        assert_eq!(decode_rapl_watts(10, 20, unit, 0.0), None);
        assert_eq!(decode_rapl_watts(10, 20, unit, -1.0), None);
        assert_eq!(decode_rapl_watts(10, 20, 0.0, 1.0), None);
    }

    #[test]
    fn decodes_intel_vcore_within_valid_window() {
        let raw_1_25v = 10_240u64 << 32;
        let v = decode_intel_vcore(raw_1_25v).unwrap();
        assert!((v - 1.25).abs() < 1e-9);

        assert_eq!(decode_intel_vcore(0), None);
        assert_eq!(decode_intel_vcore(1_000u64 << 32), None);
        assert_eq!(decode_intel_vcore(20_000u64 << 32), None);
    }

    #[test]
    fn max_core_temp_never_drops_below_package_temp() {
        assert_eq!(
            resolve_intel_max_core_temp(Some(68.0), Some(48.0)),
            Some(68.0)
        );
        assert_eq!(
            resolve_intel_max_core_temp(Some(68.0), Some(72.0)),
            Some(72.0)
        );
        assert_eq!(resolve_intel_max_core_temp(Some(65.0), None), Some(65.0));
        assert_eq!(resolve_intel_max_core_temp(None, Some(62.0)), Some(62.0));
        assert_eq!(resolve_intel_max_core_temp(None, None), None);
    }

    #[test]
    fn primed_rapl_tracker_yields_power_on_first_sample_after_min_window() {
        let mut slot = Some(EnergySample {
            raw: 1000,
            at: Instant::now() - std::time::Duration::from_millis(200),
        });
        let watts = RaplTracker::sample_energy(&mut slot, 0.01, || Some(3000))
            .expect("primed tracker yields power");
        assert!(watts > 50.0 && watts < 200.0, "unexpected watts: {watts}");
    }
}
