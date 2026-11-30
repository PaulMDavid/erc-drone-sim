//! Parameter report: what the simulation knows about the drone, and where each value came from.

use std::path::Path;

use anyhow::Context;
use drone_params::Status;

pub fn run(vehicle_path: &Path) -> anyhow::Result<()> {
    let cfg = drone_params::load_vehicle(vehicle_path)?;
    let entries = drone_physics::parameter_report(&cfg);

    println!("{} ({})\n", cfg.name, vehicle_path.display());
    let width = entries.iter().map(|e| e.path.len()).max().unwrap_or(0);
    let mut todo = 0;
    for e in &entries {
        match &e.status {
            Status::Known { value, source } => println!("  ok    {:width$}  {value}  [{source}]", e.path),
            Status::Todo { how } => {
                todo += 1;
                println!("  TODO  {:width$}  {how}", e.path);
            }
        }
    }
    println!("\n{} known, {todo} TODO", entries.len() - todo);
    if todo > 0 {
        std::process::exit(1);
    }
    drone_physics::build(&cfg).map(|_| ()).context("all values present, but the vehicle is not valid")
}
