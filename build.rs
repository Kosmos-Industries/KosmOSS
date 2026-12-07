//! Fetches Earth Orientation Parameters (EOP) from CelesTrak at build time so they can be
//! embedded in the binary.
//!
//! A failed download never fails the build: an empty file is embedded instead and the
//! simulation falls back to a runtime download or default EOP values. Set
//! `KOSMOSS_SKIP_EOP_DOWNLOAD=1` to build fully offline.

use std::env;
use std::error::Error;
use std::fs;
use std::path::{Path, PathBuf};
use std::time::Duration;

const CELESTRAK_URL: &str = "https://celestrak.org/SpaceData/EOP-All.csv";
const CACHE_FILE: &str = "eop_cache.csv";
const SKIP_ENV: &str = "KOSMOSS_SKIP_EOP_DOWNLOAD";

fn main() {
    println!("cargo:rerun-if-changed=build.rs");
    println!("cargo:rerun-if-env-changed={SKIP_ENV}");

    let out_dir = env::var_os("OUT_DIR").expect("cargo always sets OUT_DIR for build scripts");
    let cache_path = PathBuf::from(out_dir).join(CACHE_FILE);

    if env::var_os(SKIP_ENV).is_some() {
        write_placeholder(&cache_path);
        return;
    }

    if let Err(err) = fetch_eop_data(&cache_path) {
        println!("cargo:warning=could not download EOP data ({err}); embedding none");
        write_placeholder(&cache_path);
    }
}

fn fetch_eop_data(cache_path: &Path) -> Result<(), Box<dyn Error>> {
    let client = reqwest::blocking::Client::builder()
        .timeout(Duration::from_secs(30))
        .build()?;
    let bytes = client
        .get(CELESTRAK_URL)
        .send()?
        .error_for_status()?
        .bytes()?;
    fs::write(cache_path, &bytes)?;
    Ok(())
}

fn write_placeholder(cache_path: &Path) {
    // Keep a previously downloaded file rather than clobbering good data.
    if !cache_path.exists() {
        fs::write(cache_path, b"").expect("OUT_DIR must be writable");
    }
}
