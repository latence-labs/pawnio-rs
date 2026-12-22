use std::path::Path;
use std::thread;
use std::time::Duration;

use pawnio::{detect_cpu_vendor, AmdSmnReader, CpuVendor, IntelMsrReader, PawnIoError};

fn main() -> Result<(), PawnIoError> {
    let mut args = std::env::args().skip(1);
    let Some(module_path) = args.next() else {
        eprintln!("usage: read_cpu <path-to-IntelMSR.bin-or-AMDFamily17.bin> [cpu-model-name]");
        std::process::exit(2);
    };
    let cpu_name = args.next().unwrap_or_default();

    let telemetry = match detect_cpu_vendor() {
        CpuVendor::Intel => {
            let mut reader = IntelMsrReader::open_path(Path::new(&module_path))?;
            thread::sleep(Duration::from_millis(200));
            reader.read()?
        }
        CpuVendor::Amd => {
            let mut reader = AmdSmnReader::open_path(Path::new(&module_path))?;
            thread::sleep(Duration::from_millis(200));
            reader.read(&cpu_name)?
        }
        CpuVendor::Other => {
            eprintln!("unsupported CPU vendor or platform");
            return Ok(());
        }
    };

    println!("{telemetry:#?}");
    Ok(())
}
