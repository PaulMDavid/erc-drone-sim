//! `dronesim check`  - list every physical parameter with its source, or what is still missing.
//! `dronesim sitl`   - run as ArduPilot SITL physics backend (JSON protocol, UDP 9002).

mod check;
mod session;
mod sitl;

use std::net::SocketAddr;
use std::path::PathBuf;

use clap::{Parser, Subcommand};

#[derive(Parser)]
#[command(version, about)]
struct Cli {
    #[command(subcommand)]
    command: Command,
}

#[derive(Subcommand)]
enum Command {
    /// Show all vehicle parameters with their sources; exit code 1 if any is still a TODO.
    Check {
        #[arg(long, default_value = "config/mavex_v2.toml")]
        vehicle: PathBuf,
    },
    /// Physics backend for ArduPilot SITL (`sim_vehicle.py ... --model JSON:<this host>`).
    Sitl {
        #[arg(long, default_value = "config/mavex_v2.toml")]
        vehicle: PathBuf,
        #[arg(long, default_value = "config/scenarios/calm.toml")]
        scenario: PathBuf,
        #[arg(long, default_value_t = SocketAddr::from(([0, 0, 0, 0], ardupilot_json::DEFAULT_PORT)))]
        bind: SocketAddr,
    },
}

fn main() -> anyhow::Result<()> {
    match Cli::parse().command {
        Command::Check { vehicle } => check::run(&vehicle),
        Command::Sitl { vehicle, scenario, bind } => sitl::run(&vehicle, &scenario, bind),
    }
}
