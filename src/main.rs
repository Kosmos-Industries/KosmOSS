//! Runs the default KosmOSS mission and writes telemetry to `output/simulation_data.csv`.

use kosmoss::mission::{self, EopSource, MissionConfig};
use std::error::Error;
use std::fs;
use std::path::Path;
use std::time::Instant;

const OUTPUT_PATH: &str = "output/simulation_data.csv";

fn main() -> Result<(), Box<dyn Error>> {
    let output = Path::new(OUTPUT_PATH);
    if let Some(dir) = output.parent() {
        fs::create_dir_all(dir)?;
    }
    let mut writer = csv::Writer::from_path(output)?;

    let config = MissionConfig::default();
    let started = Instant::now();
    let summary = mission::run(
        &config,
        |record| writer.serialize(record),
        |event| println!("{event}"),
    )?;
    writer.flush()?;

    if summary.eop_source == EopSource::Defaults {
        eprintln!("warning: no EOP data available; ground track uses default EOP values");
    }
    println!(
        "Simulated {:.0} s ({} steps) in {:.2?}; wrote {} rows to {}",
        summary.final_time,
        summary.steps,
        started.elapsed(),
        summary.records,
        output.display(),
    );
    Ok(())
}
