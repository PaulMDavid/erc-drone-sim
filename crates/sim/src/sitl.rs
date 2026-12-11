//! Lockstep loop with ArduPilot SITL: one servo packet in -> one physics frame -> one sensor line out.
//!
//! - Same `frame_count` again: SITL resent because our reply was lost; resend, don't step.
//! - Lower `frame_count`: SITL restarted; restart the flight from the ground.

use std::net::SocketAddr;
use std::path::Path;
use std::time::Duration;

use anyhow::Context;
use ardupilot_json::Link;
use drone_physics::VehicleModel;

use crate::session::Session;
use crate::viewer::{CadMeshes, Viewer};

const STATUS_PERIOD_S: f64 = 5.0;

pub fn run(
    vehicle_path: &Path,
    scenario_path: &Path,
    bind: SocketAddr,
    viewer: bool,
    cad: Option<&CadMeshes>,
) -> anyhow::Result<()> {
    let vehicle_cfg = drone_params::load_vehicle(vehicle_path)?;
    let model =
        drone_physics::build(&vehicle_cfg).context("cannot simulate this vehicle yet (run `dronesim check`)")?;
    let scenario = drone_params::load_scenario(scenario_path)?;

    let mut view = viewer.then(|| Viewer::spawn(&model, cad)).transpose()?;
    let mut link = Link::bind(bind, Duration::from_secs(1))?;
    eprintln!("{} / {}: waiting for ArduPilot SITL on udp {bind}", vehicle_cfg.name, scenario.name);

    let new_session = |model: &VehicleModel| Session::new(model.clone(), &scenario.wind, &scenario.run);
    let mut session = new_session(&model);
    let mut last_frame: Option<u32> = None;
    let mut next_status_s = 0.0;

    loop {
        let Some(packet) = link.receive()? else { continue };
        match last_frame {
            Some(last) if packet.frame_count == last => {
                link.send(&session.sensor_frame())?;
                continue;
            }
            Some(last) if packet.frame_count < last => {
                eprintln!("SITL restarted (frame {last} -> {}), resetting vehicle", packet.frame_count);
                session = new_session(&model);
            }
            _ => {}
        }
        session.advance(&packet);
        link.send(&session.sensor_frame())?;
        last_frame = Some(packet.frame_count);
        if let Some(view) = &mut view {
            view.log(session.vehicle(), session.wind_ned(), session.wind_field())?;
        }

        let v = session.vehicle();
        if v.time_s >= next_status_s {
            next_status_s += STATUS_PERIOD_S;
            eprintln!(
                "t {:7.1} s  alt {:6.2} m  bus {:5.2} V  {:6.1} A  {}",
                v.time_s,
                -v.state.position_ned_m.z,
                v.last.power.bus_voltage_v,
                v.last.power.battery_current_a,
                if v.on_ground { "on ground" } else { "airborne" },
            );
        }
    }
}
