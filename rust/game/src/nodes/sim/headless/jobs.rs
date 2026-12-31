// SPDX-License-Identifier: GPL-3.0-or-later

//! What the player's paid drives ask of the city (`src/drive/jobs.ts` in the page): who could be
//! driven, where goods go, the way there, full bins and the dead. Every answer is the one of the game's
//! own function, whose name stands beside it. Keys are words: a number of the page's holds 53 bits.

use crate::nodes::sim::core::SimCore;
use crate::nodes::simulation_node::bins_api::{full_bins, nearest_waste_station, station_yard};
use crate::nodes::simulation_node::hearse_api::{leave_for_player, waiting_dead};
use crate::nodes::simulation_node::taxi_api::{
    delivery_buildings, fares, hospital_yard, nearest_hospital, place_of, set_riders, stop_by_road,
    taxi_route,
};
use crate::simulation::core::handles::Handle;
use crate::simulation::economy::graveyards::LeftBecause;
use godot::builtin::Vector3;
use serde_json::{Value, json};

/// The most of anything one question gets.
const MOST: f32 = 100.0;

fn point(at: Vector3) -> [f32; 3] {
    [at.x, at.y, at.z]
}

fn points(way: &[Vector3]) -> Vec<[f32; 3]> {
    way.iter().map(|&at| point(at)).collect()
}

/// A place the player drives to, or `None` where no road passes.
fn place(core: &SimCore, building: usize, zone: &str) -> Option<Value> {
    let (way, stop) = stop_by_road(core, building)?;
    let name = place_of(core, &core.allocator.buildings[building]);
    Some(json!({ "id": building, "zone": zone, "place": name, "way": points(&way), "stop": point(stop) }))
}

/// Answers a question whose name begins with `job_`.
pub(super) fn answer(core: &mut SimCore, question: &[Value]) -> Result<Value, String> {
    let number = |at: usize| question.get(at).and_then(Value::as_f64).unwrap_or(f64::NAN) as f32;
    let count = |at: usize| number(at).clamp(0.0, MOST) as usize;
    let key = |at: usize| {
        let word = question.get(at).and_then(Value::as_str).ok_or("a key is a word")?;
        word.parse::<i64>().map_err(|e| e.to_string())
    };
    let is_on = question.get(1).and_then(Value::as_bool).ok_or("on or off?");
    let near = Vector3::new(number(1), 0.0, number(2));
    Ok(match question[0].as_str().unwrap_or_default() {
        // `get_taxi_fares`: near, the radius, the least trip, the most.
        "job_fares" => (fares(core, near, number(3), number(4), count(5)).iter())
            .map(|fare| {
                let row = &fare.row;
                json!({
                    "id": fare.id, "walks": fare.walks, "way": points(&fare.way), "place": fare.place,
                    "home": fare.home, "stop": point(fare.stop), "kerb": point(fare.kerb),
                    "kind": fare.kind, "at": [row[3], row[7], row[11]],
                })
            })
            .collect(),
        // `get_delivery_places`: near, the radius, how many of each zone.
        "job_places" => (delivery_buildings(core, near, number(3), count(4)).into_iter())
            .filter_map(|(building, zone)| place(core, building, zone))
            .collect(),
        // `get_nearest_hospital`
        "job_hospital" => nearest_hospital(core, near).and_then(|building| {
            let mut out = place(core, building, "healthcare")?;
            out["yard"] = json!(points(hospital_yard(core, building).as_ref().map_or(&[], |yard| yard)));
            Some(out)
        }).into(),
        // `get_nearest_waste_station`
        "job_station" => {
            core.prepare_site_queries();
            nearest_waste_station(core, near).and_then(|building| {
                let mut out = place(core, building, "waste")?;
                out["yard"] = json!(points(&station_yard(core, building)?));
                Some(out)
            }).into()
        }
        // `get_taxi_route`: from, to.
        "job_route" => {
            let to = Vector3::new(number(3), 0.0, number(4));
            taxi_route(core, near, to)
                .map(|(way, to_kerb_m)| json!({ "points": points(&way), "to_kerb_m": to_kerb_m }))
                .into()
        }
        // `set_taxi_riders`
        "job_riders" => {
            json!(set_riders(core, question[1..].iter().filter_map(Value::as_i64).collect()))
        }
        // `get_full_bins`: near, the radius, the most.
        "job_bins" => (full_bins(core, near, number(3), count(4)).into_iter())
            .map(|full| {
                let bins: Vec<Value> = (full.rows.as_chunks::<8>().0.iter())
                    .map(|&[x, y, z, yaw, kind, place, sacks, load]| {
                        let fall = full.falls.iter().find(|&&(lies, _)| lies == place as i64);
                        json!({
                            "at": [x, y, z], "yaw": yaw, "kind": kind, "place": place, "sacks": sacks, "load": load,
                            "fall": fall.map(|(_, f)| [f.x, f.y, f.z, f.w]),
                        })
                    })
                    .collect();
                json!({
                    "key": full.key.to_string(), "kerb": point(full.kerb), "stop": point(full.stop),
                    "shed": full.shed.map(|s| [s.x, s.y, s.z, s.w]), "bins": bins,
                })
            })
            .collect(),
        // `empty_garbage_bin`
        "job_empty_bin" => {
            core.empty_bin(key(1)?, number(2) as usize);
            json!(true)
        }
        // `set_player_collects_garbage`
        "job_collects" => {
            core.rounds.player_collects = is_on?;
            json!(true)
        }
        // `set_player_drives_hearse`
        "job_hearse" => {
            leave_for_player(core, LeftBecause::Drives, is_on?);
            json!(true)
        }
        // `get_waiting_dead`: near, the most.
        "job_dead" => {
            core.prepare_site_queries();
            let core = &*core;
            let handles = &core.allocator.building_handles;
            let key = |building| (handles.handle(building).to_bits() as i64).to_string();
            let dead: Vec<Value> = (waiting_dead(core, near).into_iter())
                .filter_map(|(home, cemetery)| {
                    Some(json!({
                        "home": place(core, home, "residential")?,
                        "cemetery": place(core, cemetery, "cemetery")?,
                        "home_key": key(home), "cemetery_key": key(cemetery),
                    }))
                })
                .take(count(3))
                .collect();
            json!({ "has_cemetery": !core.households.graveyards.yards().is_empty(), "dead": dead })
        }
        // `take_dead`: whether a body still waited at the home for the cemetery.
        "job_take_dead" => {
            let [home, cemetery] = [key(1)?, key(2)?].map(|key| Handle::from_bits(key as u64));
            json!(core.households.graveyards.take(cemetery, home))
        }
        // `return_dead`
        "job_return_dead" => {
            core.households.graveyards.give_back();
            core.send_hearses();
            json!(true)
        }
        // `bury_dead`
        "job_bury_dead" => {
            core.households.graveyards.bury_carried();
            json!(true)
        }
        name => return Err(format!("no such question: {name}")),
    })
}
