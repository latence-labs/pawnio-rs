# pawnio-rs

Pure-Rust Windows `DeviceIoControl` bindings for the [PawnIO](https://pawnio.eu) kernel driver. Reads CPU MSR/SMN telemetry and controls Nuvoton/ITE Super I/O fans directly without a .NET or C++ sidecar.

## Features

- Direct `IOCTL_PIO_LOAD_BINARY` and `IOCTL_PIO_EXECUTE_FN` transport with optional SHA-256 verification (`verify_sha256`).
- Read-only Intel MSR telemetry (`IntelMSR.bin`): package/max-core temperature, TjMax distance, RAPL package/core power, and core voltage.
- Read-only AMD Family 17h–1Ah SMN/MSR telemetry (`AMDFamily17.bin`): Tdie, per-CCD max temperature, package RAPL power, and Zen 1–3 SVI2 voltage.
- Super I/O fan monitoring and control (`LpcIO.bin`) for Nuvoton `NCT6779D`/`NCT6791D`–`NCT6799D` and ITE `IT8620E`/`IT8686E`/`IT8688E`/`IT8728F`.
- Serializable firmware backup, readback-verified hardware curves (SmartFan IV / SmartGuardian), and automatic restore on `Drop`.
- Hardware-free unit testing via the `SuperIoBus` trait.

## Installation

This crate is not yet published on crates.io. Add it directly from Git:

```toml
[dependencies]
pawnio-rs = { git = "https://github.com/latence-labs/pawnio-rs", tag = "v0.1.0" }
```

Because `[lib]` sets `name = "pawnio"`, import the crate as `use pawnio::...;`.

## Usage

```rust
use std::path::Path;
use std::thread;
use std::time::Duration;
use pawnio::{detect_cpu_vendor, AmdSmnReader, CpuVendor, IntelMsrReader};

fn main() -> Result<(), pawnio::PawnIoError> {
    let telemetry = match detect_cpu_vendor() {
        CpuVendor::Intel => {
            let mut reader = IntelMsrReader::open_path(Path::new("IntelMSR.bin"))?;
            thread::sleep(Duration::from_millis(200));
            reader.read()?
        }
        CpuVendor::Amd => {
            let mut reader = AmdSmnReader::open_path(Path::new("AMDFamily17.bin"))?;
            thread::sleep(Duration::from_millis(200));
            reader.read("")?
        }
        CpuVendor::Other => return Ok(()),
    };
    println!("{telemetry:#?}");
    Ok(())
}
```

## Examples

```powershell
cargo run --example read_cpu -- path\to\IntelMSR.bin
cargo run --example probe_fans -- path\to\LpcIO.bin
```

## Driver & Module Notice

This crate does not bundle `PawnIO.sys` or any `.bin` module binaries.
It communicates solely via `DeviceIoControl` with an already-installed `PawnIO` driver (GPL-2.0 with IOCTL exception) and user-supplied `PawnIO.Modules` binaries (LGPL-2.1) by `namazso`.
Callers are responsible for obtaining, verifying, and shipping or locating those binaries under their respective licenses.

## License

Dual-licensed under [MIT](LICENSE-MIT) or [Apache-2.0](LICENSE-APACHE).
