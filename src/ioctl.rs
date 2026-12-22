//! Low-level `DeviceIoControl` transport for the PawnIO kernel driver.

use crate::PawnIoError;
use sha2::{Digest, Sha256};
use std::fmt::Write;
use std::path::Path;

pub const DEVICE_TYPE: u32 = 41394u32 << 16;
pub const IOCTL_PIO_LOAD_BINARY: u32 = DEVICE_TYPE | (0x821 << 2);
pub const IOCTL_PIO_EXECUTE_FN: u32 = DEVICE_TYPE | (0x841 << 2);
pub const FN_NAME_LENGTH: usize = 32;

pub const MUTEX_ACCESS_PCI: &str = r"\BaseNamedObjects\Access_PCI";
pub const MUTEX_ACCESS_ISABUS: &str = r"\BaseNamedObjects\Access_ISABUS.HTP.Method";

/// Verifies that `bytes` matches the expected 64-character hex SHA-256 digest.
pub fn verify_sha256(bytes: &[u8], expected_hex: &str) -> Result<(), PawnIoError> {
    let expected = expected_hex.trim();
    if expected.len() != 64 || !expected.bytes().all(|b| b.is_ascii_hexdigit()) {
        return Err(PawnIoError::InvalidInput(
            "expected SHA-256 digest must be 64 hex characters".to_string(),
        ));
    }

    let digest = Sha256::digest(bytes);
    let mut actual = String::with_capacity(64);
    for byte in digest {
        let _ = write!(&mut actual, "{byte:02x}");
    }

    if !actual.eq_ignore_ascii_case(expected) {
        return Err(PawnIoError::IntegrityMismatch {
            expected: expected.to_ascii_lowercase(),
            actual,
        });
    }

    Ok(())
}

/// Packs a NUL-padded 32-byte ASCII function name and little-endian `u64` arguments
/// for `IOCTL_PIO_EXECUTE_FN`.
pub fn encode_execute_input(fn_name: &str, input: &[u64]) -> Result<Vec<u8>, PawnIoError> {
    if fn_name.is_empty() || !fn_name.is_ascii() || fn_name.bytes().any(|b| b == 0) {
        return Err(PawnIoError::InvalidInput(
            "function name must be non-empty ASCII without NUL bytes".to_string(),
        ));
    }
    if fn_name.len() >= FN_NAME_LENGTH {
        return Err(PawnIoError::InvalidInput(format!(
            "function name exceeds {} bytes: {fn_name}",
            FN_NAME_LENGTH - 1
        )));
    }

    let payload_bytes = input
        .len()
        .checked_mul(std::mem::size_of::<u64>())
        .and_then(|n| n.checked_add(FN_NAME_LENGTH))
        .ok_or_else(|| PawnIoError::InvalidInput("input buffer size overflow".to_string()))?;

    let mut buffer = vec![0u8; payload_bytes];
    buffer[..fn_name.len()].copy_from_slice(fn_name.as_bytes());

    for (index, value) in input.iter().copied().enumerate() {
        let offset = FN_NAME_LENGTH + index * std::mem::size_of::<u64>();
        buffer[offset..offset + 8].copy_from_slice(&value.to_le_bytes());
    }

    Ok(buffer)
}

/// Decodes little-endian bytes returned by `IOCTL_PIO_EXECUTE_FN` into `out`.
pub fn decode_execute_output(bytes: &[u8], out: &mut [u64]) -> Result<usize, PawnIoError> {
    let (chunks, remainder) = bytes.as_chunks::<8>();
    if !remainder.is_empty() {
        return Err(PawnIoError::Protocol(format!(
            "unaligned output buffer ({} bytes)",
            bytes.len()
        )));
    }

    let word_count = chunks.len();
    if word_count > out.len() {
        return Err(PawnIoError::Protocol(format!(
            "output exceeds caller buffer ({word_count} > {})",
            out.len()
        )));
    }

    for (dst, &chunk) in out[..word_count].iter_mut().zip(chunks) {
        *dst = u64::from_le_bytes(chunk);
    }

    Ok(word_count)
}

pub(crate) fn module_label_from_path(path: &Path) -> String {
    path.file_name()
        .and_then(|name| name.to_str())
        .unwrap_or("module.bin")
        .to_string()
}

#[cfg(target_os = "windows")]
mod imp {
    use super::*;
    use std::ffi::c_void;
    use windows::core::PCWSTR;
    use windows::Win32::Foundation::{
        CloseHandle, GENERIC_READ, GENERIC_WRITE, HANDLE, INVALID_HANDLE_VALUE, WAIT_ABANDONED,
        WAIT_OBJECT_0,
    };
    use windows::Win32::Storage::FileSystem::{
        CreateFileW, FILE_FLAGS_AND_ATTRIBUTES, FILE_SHARE_READ, FILE_SHARE_WRITE, OPEN_EXISTING,
    };
    use windows::Win32::System::Threading::{
        CreateMutexW, OpenMutexW, ReleaseMutex, WaitForSingleObject, MUTEX_MODIFY_STATE,
        SYNCHRONIZATION_SYNCHRONIZE,
    };
    use windows::Win32::System::IO::DeviceIoControl;

    const DEVICE_PATH_PRIMARY: &str = r"\\?\GLOBALROOT\Device\PawnIO";
    const DEVICE_PATH_FALLBACK: &str = r"\\.\PawnIO";
    const HARDWARE_MUTEX_WAIT_MS: u32 = 100;

    fn to_wide_null(s: &str) -> Vec<u16> {
        s.encode_utf16().chain(std::iter::once(0)).collect()
    }

    fn open_device_handle() -> Result<HANDLE, PawnIoError> {
        let mut last_error = String::new();
        for path in [DEVICE_PATH_PRIMARY, DEVICE_PATH_FALLBACK] {
            let wide = to_wide_null(path);
            // SAFETY: `wide` is NUL-terminated and outlives the `CreateFileW` call.
            let result = unsafe {
                CreateFileW(
                    PCWSTR(wide.as_ptr()),
                    GENERIC_READ.0 | GENERIC_WRITE.0,
                    FILE_SHARE_READ | FILE_SHARE_WRITE,
                    None,
                    OPEN_EXISTING,
                    FILE_FLAGS_AND_ATTRIBUTES(0),
                    None,
                )
            };
            match result {
                Ok(handle) if handle != INVALID_HANDLE_VALUE && !handle.is_invalid() => {
                    return Ok(handle);
                }
                Ok(_) => {
                    last_error = "CreateFileW returned INVALID_HANDLE_VALUE".to_string();
                }
                Err(error) => {
                    last_error = error.to_string();
                }
            }
        }

        Err(PawnIoError::DeviceUnavailable(last_error))
    }

    /// Returns `true` if the PawnIO device object can be opened.
    pub fn is_device_available() -> bool {
        let Ok(handle) = open_device_handle() else {
            return false;
        };
        // SAFETY: `handle` is valid and owned by this function.
        unsafe {
            let _ = CloseHandle(handle);
        }
        true
    }

    /// Loaded PawnIO module bound to a single open driver handle.
    pub struct PawnIoModule {
        handle: HANDLE,
        name: String,
    }

    // SAFETY: Win32 device handles are process-wide and safe to send across threads;
    // concurrent stateful calls require external synchronization.
    unsafe impl Send for PawnIoModule {}

    impl PawnIoModule {
        /// Opens PawnIO and loads a module binary from raw bytes.
        pub fn load_from_bytes(name: &str, binary: &[u8]) -> Result<Self, PawnIoError> {
            if binary.is_empty() || binary.len() > u32::MAX as usize {
                return Err(PawnIoError::InvalidInput(format!(
                    "invalid module binary size ({} bytes) for {name}",
                    binary.len()
                )));
            }

            let handle = open_device_handle()?;
            let mut bytes_returned = 0u32;
            // SAFETY: `handle` is valid, `binary` lives for the call, and its length fits `u32`.
            let loaded = unsafe {
                DeviceIoControl(
                    handle,
                    IOCTL_PIO_LOAD_BINARY,
                    Some(binary.as_ptr().cast::<c_void>()),
                    binary.len() as u32,
                    None,
                    0,
                    Some(&mut bytes_returned),
                    None,
                )
            };

            if let Err(error) = loaded {
                // SAFETY: `handle` is valid and will not be used again on this error path.
                unsafe {
                    let _ = CloseHandle(handle);
                }
                return Err(PawnIoError::DriverCall {
                    operation: format!("load:{name}"),
                    detail: error.to_string(),
                });
            }

            Ok(Self {
                handle,
                name: name.to_string(),
            })
        }

        /// Verifies `expected_sha256_hex` against `binary` before loading it into PawnIO.
        pub fn load_from_bytes_verified(
            name: &str,
            binary: &[u8],
            expected_sha256_hex: &str,
        ) -> Result<Self, PawnIoError> {
            verify_sha256(binary, expected_sha256_hex)?;
            Self::load_from_bytes(name, binary)
        }

        /// Reads a module `.bin` file from `path` and loads it into PawnIO.
        pub fn load_from_path(path: impl AsRef<Path>) -> Result<Self, PawnIoError> {
            let path = path.as_ref();
            let binary = std::fs::read(path)?;
            Self::load_from_bytes(&module_label_from_path(path), &binary)
        }

        /// Reads a module `.bin` file from `path`, verifies its SHA-256 digest, and loads it.
        pub fn load_from_path_verified(
            path: impl AsRef<Path>,
            expected_sha256_hex: &str,
        ) -> Result<Self, PawnIoError> {
            let path = path.as_ref();
            let binary = std::fs::read(path)?;
            Self::load_from_bytes_verified(
                &module_label_from_path(path),
                &binary,
                expected_sha256_hex,
            )
        }

        /// Returns the module name label associated with this handle.
        pub fn module_name(&self) -> &str {
            &self.name
        }

        /// Executes an exported PawnIO `ioctl_*` function and decodes its `u64` outputs.
        pub fn execute(
            &self,
            fn_name: &str,
            input: &[u64],
            output: &mut [u64],
        ) -> Result<usize, PawnIoError> {
            let encoded = encode_execute_input(fn_name, input)?;
            let out_bytes_len = output
                .len()
                .checked_mul(std::mem::size_of::<u64>())
                .and_then(|n| u32::try_from(n).ok())
                .ok_or_else(|| {
                    PawnIoError::InvalidInput("output buffer size overflow".to_string())
                })?;

            let mut raw_out = vec![0u8; out_bytes_len as usize];
            let out_ptr = if raw_out.is_empty() {
                None
            } else {
                Some(raw_out.as_mut_ptr().cast::<c_void>())
            };

            let mut bytes_returned = 0u32;
            // SAFETY: `self.handle` is valid; input and output buffers live for the duration
            // of the call with exact byte lengths.
            let call = unsafe {
                DeviceIoControl(
                    self.handle,
                    IOCTL_PIO_EXECUTE_FN,
                    Some(encoded.as_ptr().cast::<c_void>()),
                    encoded.len() as u32,
                    out_ptr,
                    out_bytes_len,
                    Some(&mut bytes_returned),
                    None,
                )
            };

            if let Err(error) = call {
                return Err(PawnIoError::DriverCall {
                    operation: format!("{}:{fn_name}", self.name),
                    detail: error.to_string(),
                });
            }

            if output.is_empty() {
                return Ok(0);
            }

            let returned_len = bytes_returned as usize;
            if returned_len > raw_out.len() {
                return Err(PawnIoError::Protocol(format!(
                    "driver returned {returned_len} bytes for {} byte buffer",
                    raw_out.len()
                )));
            }

            decode_execute_output(&raw_out[..returned_len], output)
        }
    }

    impl Drop for PawnIoModule {
        fn drop(&mut self) {
            if !self.handle.is_invalid() {
                // SAFETY: `self.handle` is owned by this instance and closed once on drop.
                unsafe {
                    let _ = CloseHandle(self.handle);
                }
            }
        }
    }

    /// RAII guard for Windows named hardware mutexes (`Access_PCI`, `Access_ISABUS.HTP.Method`).
    pub struct NamedHardwareMutex {
        handle: HANDLE,
    }

    // SAFETY: Win32 mutex handles can be sent across threads when ownership transfers cleanly.
    // Note: ReleaseMutex must run on the thread that acquired the mutex; do not move while locked
    // across threads without releasing first.
    unsafe impl Send for NamedHardwareMutex {}

    impl NamedHardwareMutex {
        /// Opens or creates `name` and waits up to 100 ms to acquire ownership.
        pub fn acquire(name: &str) -> Result<Self, PawnIoError> {
            let candidates = mutex_name_candidates(name);
            let mut last_error = String::new();

            for candidate in candidates {
                let wide = to_wide_null(&candidate);
                let access = SYNCHRONIZATION_SYNCHRONIZE | MUTEX_MODIFY_STATE;
                // SAFETY: `wide` is NUL-terminated and outlives both calls.
                let handle = match unsafe { OpenMutexW(access, false, PCWSTR(wide.as_ptr())) }
                    .or_else(|_| unsafe { CreateMutexW(None, false, PCWSTR(wide.as_ptr())) })
                {
                    Ok(handle) if !handle.is_invalid() => handle,
                    Ok(_) => {
                        last_error = "invalid mutex handle".to_string();
                        continue;
                    }
                    Err(err) => {
                        last_error = err.to_string();
                        continue;
                    }
                };

                // SAFETY: `handle` is a valid mutex handle.
                let wait = unsafe { WaitForSingleObject(handle, HARDWARE_MUTEX_WAIT_MS) };
                if wait == WAIT_OBJECT_0 || wait == WAIT_ABANDONED {
                    return Ok(Self { handle });
                }

                // SAFETY: `handle` was not acquired and is closed before returning.
                unsafe {
                    let _ = CloseHandle(handle);
                }
                return Err(PawnIoError::MutexTimeout {
                    name: name.to_string(),
                    status: wait.0,
                });
            }

            Err(PawnIoError::MutexOpen {
                name: name.to_string(),
                detail: last_error,
            })
        }
    }

    impl Drop for NamedHardwareMutex {
        fn drop(&mut self) {
            if !self.handle.is_invalid() {
                // SAFETY: `self.handle` is owned by this guard and held until drop.
                unsafe {
                    let _ = ReleaseMutex(self.handle);
                    let _ = CloseHandle(self.handle);
                }
            }
        }
    }
}

#[cfg(not(target_os = "windows"))]
mod imp {
    use super::*;

    /// Always returns `false` on non-Windows targets.
    pub fn is_device_available() -> bool {
        false
    }

    /// Stub module handle on non-Windows targets.
    pub struct PawnIoModule {
        name: String,
    }

    impl PawnIoModule {
        pub fn load_from_bytes(_name: &str, _binary: &[u8]) -> Result<Self, PawnIoError> {
            Err(PawnIoError::UnsupportedPlatform)
        }

        pub fn load_from_bytes_verified(
            _name: &str,
            binary: &[u8],
            expected_sha256_hex: &str,
        ) -> Result<Self, PawnIoError> {
            verify_sha256(binary, expected_sha256_hex)?;
            Err(PawnIoError::UnsupportedPlatform)
        }

        pub fn load_from_path(_path: impl AsRef<Path>) -> Result<Self, PawnIoError> {
            Err(PawnIoError::UnsupportedPlatform)
        }

        pub fn load_from_path_verified(
            path: impl AsRef<Path>,
            expected_sha256_hex: &str,
        ) -> Result<Self, PawnIoError> {
            let binary = std::fs::read(path)?;
            verify_sha256(&binary, expected_sha256_hex)?;
            Err(PawnIoError::UnsupportedPlatform)
        }

        pub fn module_name(&self) -> &str {
            &self.name
        }

        pub fn execute(
            &self,
            _fn_name: &str,
            _input: &[u64],
            _output: &mut [u64],
        ) -> Result<usize, PawnIoError> {
            Err(PawnIoError::UnsupportedPlatform)
        }
    }

    /// Stub hardware mutex guard on non-Windows targets.
    pub struct NamedHardwareMutex;

    impl NamedHardwareMutex {
        pub fn acquire(_name: &str) -> Result<Self, PawnIoError> {
            Err(PawnIoError::UnsupportedPlatform)
        }
    }
}

pub use imp::{is_device_available, NamedHardwareMutex, PawnIoModule};

pub(crate) fn mutex_name_candidates(name: &str) -> Vec<String> {
    let mut candidates = Vec::with_capacity(2);
    if !name.is_empty() {
        candidates.push(name.to_string());
    }
    for prefix in [r"\\BaseNamedObjects\", r"\BaseNamedObjects\"] {
        if let Some(rest) = name.strip_prefix(prefix) {
            if !rest.is_empty() {
                let global = format!(r"Global\{rest}");
                if !candidates.contains(&global) {
                    candidates.push(global);
                }
            }
        }
    }
    candidates
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ioctl_codes_match_spec() {
        assert_eq!(DEVICE_TYPE, 41394u32 << 16);
        assert_eq!(IOCTL_PIO_LOAD_BINARY, 0xA1B2_2084);
        assert_eq!(IOCTL_PIO_EXECUTE_FN, 0xA1B2_2104);
    }

    #[test]
    fn verifies_sha256_case_insensitively_and_rejects_mismatch() {
        let expected = "2cf24dba5fb0a30e26e83b2ac5b9e29e1b161e5c1fa7425e73043362938b9824";
        assert!(verify_sha256(b"hello", expected).is_ok());
        assert!(verify_sha256(b"hello", &expected.to_ascii_uppercase()).is_ok());
        assert!(matches!(
            verify_sha256(b"world", expected),
            Err(PawnIoError::IntegrityMismatch { .. })
        ));
        assert!(matches!(
            verify_sha256(b"hello", "not-a-digest"),
            Err(PawnIoError::InvalidInput(_))
        ));
    }

    #[test]
    fn encode_execute_input_packs_nul_padded_name_and_le_u64s() {
        let encoded = encode_execute_input("ioctl_read_msr", &[0x1B1, 0x1234_5678_9ABC_DEF0])
            .expect("valid input encodes");
        assert_eq!(encoded.len(), 32 + 16);
        assert_eq!(&encoded[..14], b"ioctl_read_msr");
        assert!(encoded[14..32].iter().all(|&b| b == 0));
        assert_eq!(&encoded[32..40], &0x1B1u64.to_le_bytes());
        assert_eq!(&encoded[40..48], &0x1234_5678_9ABC_DEF0u64.to_le_bytes());
    }

    #[test]
    fn encode_execute_input_allows_empty_args_and_max_31_char_name() {
        let max_name = "a".repeat(31);
        let encoded = encode_execute_input(&max_name, &[]).expect("31-char name fits with NUL");
        assert_eq!(encoded.len(), 32);
        assert_eq!(encoded[31], 0);
    }

    #[test]
    fn encode_execute_input_rejects_invalid_names() {
        assert!(encode_execute_input("", &[1]).is_err());
        assert!(encode_execute_input(&"a".repeat(32), &[]).is_err());
        assert!(encode_execute_input("bad\0name", &[]).is_err());
        assert!(encode_execute_input("é", &[]).is_err());
    }

    #[test]
    fn decode_execute_output_unpacks_le_u64_words() {
        let mut raw = Vec::new();
        raw.extend_from_slice(&0xDEAD_BEEF_CAFE_BABEu64.to_le_bytes());
        raw.extend_from_slice(&42u64.to_le_bytes());

        let mut out = [0u64; 3];
        let count = decode_execute_output(&raw, &mut out).expect("aligned bytes decode");
        assert_eq!(count, 2);
        assert_eq!(out[0], 0xDEAD_BEEF_CAFE_BABE);
        assert_eq!(out[1], 42);
        assert_eq!(out[2], 0);
    }

    #[test]
    fn decode_execute_output_rejects_unaligned_or_oversized_responses() {
        let mut out = [0u64; 1];
        assert!(decode_execute_output(&[1, 2, 3], &mut out).is_err());
        assert!(decode_execute_output(&[0u8; 16], &mut out).is_err());
    }

    #[test]
    fn mutex_candidates_add_global_fallback_for_base_named_objects() {
        assert_eq!(
            mutex_name_candidates(MUTEX_ACCESS_PCI),
            vec![
                r"\BaseNamedObjects\Access_PCI".to_string(),
                r"Global\Access_PCI".to_string()
            ]
        );
        assert_eq!(
            mutex_name_candidates(MUTEX_ACCESS_ISABUS),
            vec![
                r"\BaseNamedObjects\Access_ISABUS.HTP.Method".to_string(),
                r"Global\Access_ISABUS.HTP.Method".to_string()
            ]
        );
    }
}
