//! `dronesim check`  - list every physical parameter with its source, or what is still missing.
//! `dronesim sitl`   - run as ArduPilot SITL physics backend (JSON protocol, UDP 9002).

mod check;
mod session;
mod sitl;
#[cfg(feature = "viewer")]
mod stl;
#[cfg_attr(not(feature = "viewer"), path = "viewer_stub.rs")]
mod viewer;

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
        /// Open a live 3D view (build with `--features viewer`, needs `rerun` 0.43.2 on PATH).
        #[arg(long)]
        viewer: bool,
        /// Directory of CAD STL meshes to draw on the drone (display only).
        #[arg(long, requires = "viewer")]
        cad_meshes: Option<PathBuf>,
        /// Propeller-plane height in the CAD frame, mm (aligns the meshes with the physics datum).
        #[arg(long, requires = "cad_meshes")]
        cad_prop_plane_mm: Option<f64>,
    },
}

fn main() -> anyhow::Result<()> {
    match Cli::parse().command {
        Command::Check { vehicle } => check::run(&vehicle),
        Command::Sitl { vehicle, scenario, bind, viewer, cad_meshes, cad_prop_plane_mm } => {
            let cad = cad_meshes.map(|dir| viewer::CadMeshes { dir, prop_plane_mm: cad_prop_plane_mm.unwrap_or(0.0) });
            sitl::run(&vehicle, &scenario, bind, viewer, cad.as_ref())
        }
    }
}
