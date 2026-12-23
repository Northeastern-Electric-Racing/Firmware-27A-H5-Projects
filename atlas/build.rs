use std::{env, path::PathBuf};

fn main() {
    let manifest = PathBuf::from(env::var_os("CARGO_MANIFEST_DIR").unwrap());
    println!("cargo:rerun-if-env-changed=BOOTLOADER_ECU");
    let name = match env::var("BOOTLOADER_ECU") {
        Ok(name) => name,
        Err(env::VarError::NotPresent) => "bms".into(),
        Err(error) => panic!("Invalid BOOTLOADER_ECU: {error}"),
    };
    // Reject ECUs that ecus.json does not list for this MCU.
    can_bootloader_config::generate("stm32h563zi", &name).unwrap_or_else(|error| panic!("{error}"));

    println!("cargo:rustc-link-arg-bins=--nmagic");
    println!("cargo:rustc-link-arg-bins=-Tlink.x");
    println!("cargo:rustc-link-arg-bins=-Tdefmt.x");
    println!("cargo:rustc-link-search={}", manifest.display());
    println!("cargo:rerun-if-changed=memory.x");
}
