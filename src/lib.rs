//! Windows `DeviceIoControl` bindings for the PawnIO kernel driver.

pub mod amd_smn;
pub mod intel_msr;
pub mod ioctl;
pub mod superio_fans;

pub use amd_smn::AmdSmnReader;
pub use intel_msr::IntelMsrReader;
pub use ioctl::{
    decode_execute_output, encode_execute_input, is_device_available, verify_sha256,
    NamedHardwareMutex, PawnIoModule, DEVICE_TYPE, FN_NAME_LENGTH, IOCTL_PIO_EXECUTE_FN,
    IOCTL_PIO_LOAD_BINARY, MUTEX_ACCESS_ISABUS, MUTEX_ACCESS_PCI,
};
pub use superio_fans::{
    apply_safety_guardrails, fit_curve_to_hardware, interpolate_curve, FanChannel, FanCurvePoint,
    HardwareFanCurve, PawnIoLpcBus, SavedIteRegister, SavedIteSmartGuardian, SavedNuvotonRegister,
    SavedNuvotonSmartFan4, SavedSuperIoBackup, SuperIoBus, SuperIoChip, SuperIoFanController,
    SuperIoSnapshot, TempReading, CHASSIS_LOAD_MIN_DUTY_PCT, CHASSIS_LOAD_TEMP_C,
    CPU_PUMP_IDLE_MIN_DUTY_PCT, CPU_PUMP_LOAD_MIN_DUTY_PCT, CPU_PUMP_LOAD_TEMP_C,
    THERMAL_EMERGENCY_TEMP_C,
};

use serde::{Deserialize, Serialize};
use thiserror::Error;

/// Errors returned by PawnIO device transport, module loading, and hardware access.
#[derive(Debug, Error)]
pub enum PawnIoError {
    #[error("invalid input: {0}")]
    InvalidInput(String),

    #[error("PawnIO device unavailable: {0}")]
    DeviceUnavailable(String),

    #[error("I/O error: {0}")]
    Io(#[from] std::io::Error),

    #[error("module SHA-256 mismatch (expected {expected}, actual {actual})")]
    IntegrityMismatch { expected: String, actual: String },

    #[error("driver call failed ({operation}): {detail}")]
    DriverCall { operation: String, detail: String },

    #[error("protocol error: {0}")]
    Protocol(String),

    #[error("hardware mutex {name} timed out (wait status {status})")]
    MutexTimeout { name: String, status: u32 },

    #[error("failed to open hardware mutex {name}: {detail}")]
    MutexOpen { name: String, detail: String },

    #[error("PawnIO is only supported on Windows")]
    UnsupportedPlatform,

    #[error("hardware curve rejected: {0}")]
    HardwareCurveRejected(String),

    #[error("invalid fan channel index: {channel}")]
    InvalidChannel { channel: usize },

    #[error("incompatible Super I/O backup: {0}")]
    BackupMismatch(String),
}

/// CPU vendor detected via CPUID leaf 0 or model string.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub enum CpuVendor {
    Intel,
    Amd,
    Other,
}

/// Typed CPU telemetry snapshot read from Intel MSRs or AMD SMN/MSRs.
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub struct CpuTelemetry {
    pub package_temp_c: Option<f64>,
    pub max_core_temp_c: Option<f64>,
    pub tjmax_distance_c: Option<f64>,
    pub package_power_w: Option<f64>,
    pub core_power_w: Option<f64>,
    pub core_voltage_v: Option<f64>,
}

/// Detects the host CPU vendor using `CPUID(0)` on x86-64 Windows.
#[cfg(all(target_os = "windows", target_arch = "x86_64"))]
pub fn detect_cpu_vendor() -> CpuVendor {
    let cpuid = core::arch::x86_64::__cpuid(0);
    let mut vendor = [0u8; 12];
    vendor[0..4].copy_from_slice(&cpuid.ebx.to_le_bytes());
    vendor[4..8].copy_from_slice(&cpuid.edx.to_le_bytes());
    vendor[8..12].copy_from_slice(&cpuid.ecx.to_le_bytes());
    match &vendor {
        b"GenuineIntel" => CpuVendor::Intel,
        b"AuthenticAMD" => CpuVendor::Amd,
        _ => CpuVendor::Other,
    }
}

/// Returns [`CpuVendor::Other`] on non-Windows or non-x86-64 targets.
#[cfg(not(all(target_os = "windows", target_arch = "x86_64")))]
pub fn detect_cpu_vendor() -> CpuVendor {
    CpuVendor::Other
}

/// Infers [`CpuVendor`] from a CPU brand string.
pub fn vendor_from_cpu_name(cpu_name: &str) -> CpuVendor {
    let lower = cpu_name.to_ascii_lowercase();
    if lower.contains("intel") {
        CpuVendor::Intel
    } else if lower.contains("amd") || lower.contains("ryzen") || lower.contains("epyc") {
        CpuVendor::Amd
    } else {
        CpuVendor::Other
    }
}

pub(crate) fn round3(value: f64) -> f64 {
    (value * 1000.0).round() / 1000.0
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn infers_cpu_vendor_from_name() {
        assert_eq!(
            vendor_from_cpu_name("Intel Core i7-14700K"),
            CpuVendor::Intel
        );
        assert_eq!(vendor_from_cpu_name("AMD Ryzen 7 7800X3D"), CpuVendor::Amd);
        assert_eq!(vendor_from_cpu_name("Unknown CPU"), CpuVendor::Other);
    }
}
