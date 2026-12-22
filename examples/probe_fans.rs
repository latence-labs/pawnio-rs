use std::path::Path;

use pawnio::{PawnIoError, PawnIoLpcBus, SuperIoFanController};

fn main() -> Result<(), PawnIoError> {
    let Some(module_path) = std::env::args().nth(1) else {
        eprintln!("usage: probe_fans <path-to-LpcIO.bin>");
        std::process::exit(2);
    };

    let bus = PawnIoLpcBus::open_path(Path::new(&module_path))?;
    match SuperIoFanController::probe(bus)? {
        Some(mut controller) => {
            let snapshot = controller.read_snapshot()?;
            println!("{snapshot:#?}");
        }
        None => {
            println!("no supported Nuvoton or ITE Super I/O chip detected");
        }
    }

    Ok(())
}
