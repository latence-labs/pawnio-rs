//! Read-only AMD Family 17h–1Ah (Zen 1–5) CPU telemetry via `AMDFamily17.bin`.

use crate::intel_msr::{decode_rapl_energy_unit, EnergySample, RaplTracker};
use crate::ioctl::{NamedHardwareMutex, PawnIoModule, MUTEX_ACCESS_PCI};
use crate::{round3, CpuTelemetry, PawnIoError};
use std::path::Path;
use std::time::Instant;

pub const MODULE_NAME: &str = "AMDFamily17.bin";

// AMD PPR thermal SMN register offsets relative to SMN base.
pub const SMN_THM_TCON_CUR_TMP: u64 = 0x0005_9800;
pub const SMN_CCD_TEMP_ZEN2_3: u64 = 0x0005_9954;
pub const SMN_CCD_TEMP_GENOA_REMBRANDT: u64 = 0x0005_9B00;
pub const SMN_CCD_TEMP_ZEN4_5: u64 = 0x0005_9B08;
pub const SMN_CCD_TEMP_TURIN: u64 = 0x0005_99F0;

pub const MSR_AMD_HW_PSTATE_STATUS: u64 = 0xC001_0293;
pub const MSR_AMD_PWR_UNIT: u64 = 0xC001_0299;
pub const MSR_AMD_PKG_ENERGY_STAT: u64 = 0xC001_029B;

/// Extracts `(family, model)` from CPUID leaf 1 `EAX`.
pub fn decode_cpuid_family_model(eax: u32) -> (u32, u32) {
    let base_family = (eax >> 8) & 0x0F;
    let ext_family = (eax >> 20) & 0xFF;
    let base_model = (eax >> 4) & 0x0F;
    let ext_model = (eax >> 16) & 0x0F;
    let family = if base_family == 0x0F {
        base_family + ext_family
    } else {
        base_family
    };
    let model = if base_family == 0x06 || base_family == 0x0F {
        (ext_model << 4) | base_model
    } else {
        base_model
    };
    (family, model)
}

#[cfg(target_arch = "x86_64")]
fn read_host_cpuid_family_model() -> (u32, u32) {
    let cpuid = core::arch::x86_64::__cpuid(1);
    decode_cpuid_family_model(cpuid.eax)
}

#[cfg(not(target_arch = "x86_64"))]
fn read_host_cpuid_family_model() -> (u32, u32) {
    (0, 0)
}

/// Returns `(smn_ccd_base_offset, max_ccd_count)` per AMD PPR for Family 17h–1Ah.
/// Returns `None` on Zen 1 / Zen+ where no per-CCD registers exist.
pub fn amd_ccd_layout(family: u32, model: u32) -> Option<(u64, usize)> {
    match (family, model) {
        (0x17, 0x30..=0x3F | 0x60..=0x7F) | (0x19, 0x00..=0x0F | 0x20..=0x2F | 0x50..=0x5F) => {
            Some((SMN_CCD_TEMP_ZEN2_3, 8))
        }
        (0x19, 0x10..=0x1F) => Some((SMN_CCD_TEMP_GENOA_REMBRANDT, 12)),
        (0x19, 0x40..=0x4F) => Some((SMN_CCD_TEMP_GENOA_REMBRANDT, 8)),
        (0x19, 0x60..=0x7F) | (0x1A, 0x20..=0x4F) => Some((SMN_CCD_TEMP_ZEN4_5, 8)),
        (0x1A, 0x00..=0x1F) => Some((SMN_CCD_TEMP_TURIN, 16)),
        _ => None,
    }
}

/// Returns the fixed Zen 1 / Zen+ `Tctl - Tdie` offset in degrees Celsius.
pub fn amd_tctl_offset_c(cpu_name: &str) -> f64 {
    let lower = cpu_name.to_ascii_lowercase();
    if lower.contains("threadripper") {
        if [
            "1900x", "1920x", "1950x", "2920x", "2950x", "2970wx", "2990wx",
        ]
        .iter()
        .any(|sku| lower.contains(sku))
        {
            return 27.0;
        }
        return 0.0;
    }
    if lower.contains("ryzen") {
        if ["1600x", "1700x", "1800x"]
            .iter()
            .any(|sku| lower.contains(sku))
        {
            return 20.0;
        }
        if lower.contains("2700x") {
            return 10.0;
        }
    }
    0.0
}

/// Decodes AMD `THM_TCON_CUR_TMP` (`SMN 0x0005_9800`):
/// `((val >> 21) & 0x7FF) * 0.125`, minus `49.0` when bit 19 is set.
pub fn decode_amd_tctl_temp(val: u32) -> Option<f64> {
    if val == 0 || val == u32::MAX {
        return None;
    }
    let raw = ((val >> 21) & 0x7FF) as f64;
    let mut temp = raw * 0.125;
    if (val & (1 << 19)) != 0 {
        temp -= 49.0;
    }
    if temp.is_finite() && (-40.0..=150.0).contains(&temp) {
        Some(temp)
    } else {
        None
    }
}

/// Decodes AMD `Tdie` temperature from `THM_TCON_CUR_TMP` (`SMN 0x0005_9800`).
pub fn decode_amd_tdie_temp(val: u32, cpu_name: &str) -> Option<f64> {
    let tctl = decode_amd_tctl_temp(val)?;
    let tdie = tctl - amd_tctl_offset_c(cpu_name);
    (tdie.is_finite() && (-40.0..=150.0).contains(&tdie)).then_some(tdie)
}

/// Decodes one AMD CCD die temperature (`SMN <ccd_base> + i * 4`).
/// Valid when bit 11 (`0x800`) is set; `temp = (val & 0x7FF) * 0.125 - 49.0`.
pub fn decode_amd_ccd_temp(val: u32) -> Option<f64> {
    if val == u32::MAX || (val & 0x800) == 0 {
        return None;
    }
    let temp = f64::from(val & 0x7FF) * 0.125 - 49.0;
    if temp.is_finite() && (-40.0..=150.0).contains(&temp) {
        Some(temp)
    } else {
        None
    }
}

/// Returns `true` for Zen 1–3 (`Family 17h`, `Family 19h model < 0x60`) where
/// `MSR_AMD_HW_PSTATE_STATUS` (`0xC001_0293`) uses 8-bit SVI2 VID encoding.
pub fn supports_svi2_pstate_voltage(family: u32, model: u32) -> bool {
    family == 0x17 || (family == 0x19 && model < 0x60)
}

/// Decodes Zen 1–3 SVI2 core voltage from `MSR_AMD_HW_PSTATE_STATUS` (`0xC001_0293`):
/// `volts = 1.55 - 0.00625 * ((msr_val >> 14) & 0xFF)`.
pub fn decode_amd_svi2_pstate_voltage(msr_val: u64) -> Option<f64> {
    let vid = ((msr_val >> 14) & 0xFF) as u32;
    if vid == 0xFF {
        return None;
    }
    let volts = 1.55 - 0.00625 * f64::from(vid);
    (volts.is_finite() && (0.2..=2.2).contains(&volts)).then_some(volts)
}

/// Stateful read-only AMD Family 17h–1Ah telemetry reader backed by `AMDFamily17.bin`.
pub struct AmdSmnReader {
    module: PawnIoModule,
    rapl: RaplTracker,
    family: u32,
    model: u32,
    ccd_layout: Option<(u64, usize)>,
    ccd_probed: bool,
    active_ccd_mask: u16,
}

impl AmdSmnReader {
    /// Opens an `AMDFamily17.bin` module from `path`.
    pub fn open_path(path: impl AsRef<Path>) -> Result<Self, PawnIoError> {
        let module = PawnIoModule::load_from_path(path)?;
        Ok(Self::from_module(module))
    }

    /// Opens an `AMDFamily17.bin` module from `path` after verifying its SHA-256 digest.
    pub fn open_path_verified(
        path: impl AsRef<Path>,
        expected_sha256_hex: &str,
    ) -> Result<Self, PawnIoError> {
        let module = PawnIoModule::load_from_path_verified(path, expected_sha256_hex)?;
        Ok(Self::from_module(module))
    }

    /// Opens an `AMDFamily17.bin` module from raw bytes.
    pub fn from_bytes(binary: &[u8]) -> Result<Self, PawnIoError> {
        let module = PawnIoModule::load_from_bytes(MODULE_NAME, binary)?;
        Ok(Self::from_module(module))
    }

    /// Opens an `AMDFamily17.bin` module from raw bytes after verifying its SHA-256 digest.
    pub fn from_bytes_verified(
        binary: &[u8],
        expected_sha256_hex: &str,
    ) -> Result<Self, PawnIoError> {
        let module =
            PawnIoModule::load_from_bytes_verified(MODULE_NAME, binary, expected_sha256_hex)?;
        Ok(Self::from_module(module))
    }

    fn from_module(module: PawnIoModule) -> Self {
        let (family, model) = read_host_cpuid_family_model();
        let ccd_layout = amd_ccd_layout(family, model);
        let mut reader = Self {
            module,
            rapl: RaplTracker::default(),
            family,
            model,
            ccd_layout,
            ccd_probed: ccd_layout.is_none(),
            active_ccd_mask: 0,
        };
        if reader.ccd_layout.is_some() {
            if let Ok(_pci_guard) = NamedHardwareMutex::acquire(MUTEX_ACCESS_PCI) {
                reader.probe_active_ccds_locked();
            }
        }
        reader.prime_rapl();
        reader
    }

    fn read_msr(&self, msr: u64) -> Result<u64, PawnIoError> {
        let mut out = [0u64; 1];
        let count = self.module.execute("ioctl_read_msr", &[msr], &mut out)?;
        if count == 0 {
            return Err(PawnIoError::Protocol(format!(
                "AMD MSR 0x{msr:X} read returned no data"
            )));
        }
        Ok(out[0])
    }

    fn read_smn(&self, offset: u64) -> Result<u32, PawnIoError> {
        let mut out = [0u64; 1];
        let count = self.module.execute("ioctl_read_smn", &[offset], &mut out)?;
        if count == 0 {
            return Err(PawnIoError::Protocol(format!(
                "AMD SMN 0x{offset:X} read returned no data"
            )));
        }
        Ok(out[0] as u32)
    }

    fn probe_active_ccds_locked(&mut self) {
        let Some((base, max_ccds)) = self.ccd_layout else {
            self.ccd_probed = true;
            self.active_ccd_mask = 0;
            return;
        };
        let mut mask = 0u16;
        for i in 0..max_ccds.min(16) {
            let offset = base + (i as u64) * 4;
            if let Ok(raw) = self.read_smn(offset) {
                if decode_amd_ccd_temp(raw).is_some() {
                    mask |= 1u16 << i;
                }
            }
        }
        self.active_ccd_mask = mask;
        self.ccd_probed = true;
    }

    fn resolve_energy_unit(&mut self) -> Option<f64> {
        if let Some(unit) = self.rapl.energy_unit {
            return Some(unit);
        }
        let raw = self.read_msr(MSR_AMD_PWR_UNIT).ok()?;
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
            if let Ok(raw) = self.read_msr(MSR_AMD_PKG_ENERGY_STAT) {
                self.rapl.pkg_prev = Some(EnergySample {
                    raw,
                    at: Instant::now(),
                });
            }
        }
    }

    /// Reads current AMD Tdie/CCD temperatures, package RAPL power, and Zen 1–3 SVI2 voltage.
    /// Pass `cpu_name` (or `""`) to apply Zen 1 / Zen+ `Tctl - Tdie` offsets where applicable.
    pub fn read(&mut self, cpu_name: &str) -> Result<CpuTelemetry, PawnIoError> {
        let mut telemetry = CpuTelemetry::default();

        // SMN reads use PCI BDF 0:0:0 index/data registers 0x60/0x64 under `Access_PCI`.
        if let Ok(_pci_guard) = NamedHardwareMutex::acquire(MUTEX_ACCESS_PCI) {
            let tdie = self
                .read_smn(SMN_THM_TCON_CUR_TMP)
                .ok()
                .and_then(|raw| decode_amd_tdie_temp(raw, cpu_name));
            telemetry.package_temp_c = tdie.map(round3);

            if !self.ccd_probed {
                self.probe_active_ccds_locked();
            }
            let mut max_ccd: Option<f64> = None;
            if let Some((base, max_ccds)) = self.ccd_layout {
                for i in 0..max_ccds.min(16) {
                    if (self.active_ccd_mask & (1u16 << i)) == 0 {
                        continue;
                    }
                    let offset = base + (i as u64) * 4;
                    let Ok(raw) = self.read_smn(offset) else {
                        continue;
                    };
                    if let Some(temp) = decode_amd_ccd_temp(raw) {
                        max_ccd = Some(match max_ccd {
                            Some(prev) => prev.max(temp),
                            None => temp,
                        });
                    }
                }
            }
            telemetry.max_core_temp_c = max_ccd.or(tdie).map(round3);
        }

        if let Some(unit) = self.resolve_energy_unit() {
            let module = &self.module;
            telemetry.package_power_w =
                RaplTracker::sample_energy(&mut self.rapl.pkg_prev, unit, || {
                    let mut out = [0u64; 1];
                    module
                        .execute("ioctl_read_msr", &[MSR_AMD_PKG_ENERGY_STAT], &mut out)
                        .ok()
                        .filter(|&n| n > 0)
                        .map(|_| out[0])
                })
                .map(round3);
        }

        // SVI2 decoding applies only below Zen 4; Zen 4/5 use SVI3.
        if supports_svi2_pstate_voltage(self.family, self.model) {
            if let Ok(raw) = self.read_msr(MSR_AMD_HW_PSTATE_STATUS) {
                telemetry.core_voltage_v = decode_amd_svi2_pstate_voltage(raw).map(round3);
            }
        }

        Ok(telemetry)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn decodes_amd_tctl_temperature_with_and_without_49c_offset() {
        assert_eq!(decode_amd_tctl_temp(0), None);
        assert_eq!(decode_amd_tctl_temp(u32::MAX), None);

        assert_eq!(decode_amd_tctl_temp(520u32 << 21), Some(65.0));
        assert_eq!(
            decode_amd_tctl_temp((912u32 << 21) | (1u32 << 19)),
            Some(65.0)
        );
    }

    #[test]
    fn applies_zen1_and_zen_plus_tctl_model_offsets_only_where_required() {
        assert_eq!(
            amd_tctl_offset_c("AMD Ryzen 7 1700X Eight-Core Processor"),
            20.0
        );
        assert_eq!(
            amd_tctl_offset_c("AMD Ryzen 7 1800X Eight-Core Processor"),
            20.0
        );
        assert_eq!(
            amd_tctl_offset_c("AMD Ryzen 5 1600X Six-Core Processor"),
            20.0
        );
        assert_eq!(
            amd_tctl_offset_c("AMD Ryzen 7 2700X Eight-Core Processor"),
            10.0
        );
        assert_eq!(
            amd_tctl_offset_c("AMD Ryzen Threadripper 1950X 16-Core"),
            27.0
        );
        assert_eq!(
            amd_tctl_offset_c("AMD Ryzen Threadripper 2990WX 32-Core"),
            27.0
        );
        assert_eq!(
            amd_tctl_offset_c("AMD Ryzen 7 1700 Eight-Core Processor"),
            0.0
        );
        assert_eq!(amd_tctl_offset_c("AMD Ryzen 7 5800X3D"), 0.0);
        assert_eq!(amd_tctl_offset_c("AMD Ryzen 7 7800X3D"), 0.0);
        assert_eq!(amd_tctl_offset_c("AMD Ryzen 7 9800X3D"), 0.0);
        assert_eq!(amd_tctl_offset_c("AMD Ryzen Threadripper 3970X"), 0.0);

        let tctl_85c = 680u32 << 21;
        assert_eq!(
            decode_amd_tdie_temp(tctl_85c, "AMD Ryzen 7 1800X"),
            Some(65.0)
        );
        assert_eq!(
            decode_amd_tdie_temp(tctl_85c, "AMD Ryzen 7 2700X"),
            Some(75.0)
        );
        assert_eq!(
            decode_amd_tdie_temp(tctl_85c, "AMD Ryzen Threadripper 2950X"),
            Some(58.0)
        );
        assert_eq!(
            decode_amd_tdie_temp(tctl_85c, "AMD Ryzen 7 9800X3D"),
            Some(85.0)
        );
    }

    #[test]
    fn selects_exact_smn_ccd_layout_across_zen1_to_zen5() {
        let matisse_eax = (0x08 << 20) | (0x7 << 16) | (0x0F << 8) | (0x1 << 4);
        assert_eq!(decode_cpuid_family_model(matisse_eax), (0x17, 0x71));

        let raphael_eax = (0x0A << 20) | (0x6 << 16) | (0x0F << 8) | (0x1 << 4);
        assert_eq!(decode_cpuid_family_model(raphael_eax), (0x19, 0x61));

        let granite_eax = (0x0B << 20) | (0x4 << 16) | (0x0F << 8) | (0x4 << 4);
        assert_eq!(decode_cpuid_family_model(granite_eax), (0x1A, 0x44));

        assert_eq!(amd_ccd_layout(0x17, 0x01), None);
        assert_eq!(amd_ccd_layout(0x17, 0x08), None);
        assert_eq!(amd_ccd_layout(0x17, 0x71), Some((0x0005_9954, 8)));
        assert_eq!(amd_ccd_layout(0x19, 0x21), Some((0x0005_9954, 8)));
        assert_eq!(amd_ccd_layout(0x19, 0x11), Some((0x0005_9B00, 12)));
        assert_eq!(amd_ccd_layout(0x19, 0x44), Some((0x0005_9B00, 8)));
        assert_eq!(amd_ccd_layout(0x19, 0x61), Some((0x0005_9B08, 8)));
        assert_eq!(amd_ccd_layout(0x19, 0x74), Some((0x0005_9B08, 8)));
        assert_eq!(amd_ccd_layout(0x1A, 0x24), Some((0x0005_9B08, 8)));
        assert_eq!(amd_ccd_layout(0x1A, 0x44), Some((0x0005_9B08, 8)));
        assert_eq!(amd_ccd_layout(0x1A, 0x02), Some((0x0005_99F0, 16)));
    }

    #[test]
    fn svi2_voltage_decoding_is_gated_below_zen4() {
        assert!(supports_svi2_pstate_voltage(0x17, 0x01));
        assert!(supports_svi2_pstate_voltage(0x17, 0x71));
        assert!(supports_svi2_pstate_voltage(0x19, 0x21));
        assert!(supports_svi2_pstate_voltage(0x19, 0x50));
        assert!(!supports_svi2_pstate_voltage(0x19, 0x61));
        assert!(!supports_svi2_pstate_voltage(0x19, 0x74));
        assert!(!supports_svi2_pstate_voltage(0x1A, 0x44));
        assert!(!supports_svi2_pstate_voltage(0x1A, 0x02));
        assert!(!supports_svi2_pstate_voltage(0, 0));

        let v = decode_amd_svi2_pstate_voltage(48u64 << 14).expect("valid SVI2");
        assert!((v - 1.25).abs() < 1e-9);
        assert_eq!(decode_amd_svi2_pstate_voltage(0xFFu64 << 14), None);
        assert_eq!(decode_amd_svi2_pstate_voltage(240u64 << 14), None);
    }

    #[test]
    fn decodes_amd_ccd_die_temperature_and_rejects_unimplemented_registers() {
        assert_eq!(decode_amd_ccd_temp(0), None);
        assert_eq!(decode_amd_ccd_temp(0x400), None);
        assert_eq!(decode_amd_ccd_temp(u32::MAX), None);
        assert_eq!(decode_amd_ccd_temp(0x800 | 896), Some(63.0));
    }
}
