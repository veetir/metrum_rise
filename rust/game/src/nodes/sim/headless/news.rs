// SPDX-License-Identifier: GPL-3.0-or-later

//! What the city's phone tells the player, all of one moment (`src/ui/phone/city.ts` in the page).
//! Every rule and every order is the one of the game's own functions, whose names stand beside.

use crate::nodes::sim::core::SimCore;
use crate::nodes::sim::render::agent_inspection::on_ground;
use crate::nodes::simulation_node::bins_api::nearest_waste_station;
use crate::nodes::simulation_node::economy_api::city_calls;
use crate::nodes::simulation_node::hearse_api::waiting_dead;
use crate::nodes::simulation_node::taxi_api::stop_by_road;
use crate::simulation::economy::households::ClosingCause;
use godot::builtin::Vector3;
use serde_json::{Map, Value, json};

/// So many of the dead and so many streets, as the game's phone asks for.
const DEAD: usize = 20;
const STREETS: usize = 1000;

fn place(at: Vector3) -> [f32; 3] {
    [at.x, at.y, at.z]
}

/// O(buildings).
pub(super) fn news(core: &mut SimCore) -> Value {
    core.prepare_site_queries();
    let core = &*core;
    // `get_growth_overview`
    let names = ["residential", "commercial", "industrial"];
    let growth: Map<String, Value> = (names.into_iter().zip(core.demand.growth_display()))
        .map(|(name, growth)| {
            let figures: Map<String, Value> =
                growth.figures.iter().map(|(name, value)| ((*name).into(), json!(value))).collect();
            (name.into(), json!({ "bar": growth.bar, "figures": figures, "notes": growth.notes }))
        })
        .collect();
    // `get_waiting_dead`
    let handles = &core.allocator.building_handles;
    let dead: Vec<Value> = (waiting_dead(core, Vector3::ZERO).into_iter())
        .filter_map(|(home, cemetery)| {
            let (_, stop) = stop_by_road(core, home)?;
            stop_by_road(core, cemetery)?;
            let key = (handles.handle(home).to_bits() as i64).to_string();
            Some(json!({ "id": home, "home_key": key, "at": place(stop) }))
        })
        .take(DEAD)
        .collect();
    // `get_garbage_overview`
    let streets: Vec<Value> = (core.garbage_overview().streets.iter().take(STREETS))
        .map(|street| {
            let at = place(on_ground(core, street.at, 0.0));
            json!({ "at": at, "buildings": street.buildings, "days": street.days })
        })
        .collect();
    // `get_gridlock_report`, `get_stranded_walkers_report`
    let jams: Vec<_> = core.gridlock_junctions().map(|(_, at)| place(at)).collect();
    let stranded: Vec<_> = core.stranded_places().map(|(_, at)| place(at)).collect();
    let walkers: u32 = core.stranded_places().map(|(walkers, _)| walkers).sum();
    // `get_burial_warnings`, `get_schooling_warnings`
    let [no_grave, not_fetched] = core.households.graveyards.warnings(core.time.day_index);
    let [children, jobs] = core.households.schooling.warnings();
    let calls = city_calls(core);
    let closing = calls.closing.map(|first| {
        let mut out = json!({
            "count": first.count, "name": first.name, "at": place(first.at), "cause": first.word(),
        });
        if let ClosingCause::Workers { workers, jobs } = first.cause {
            out["workers"] = json!(workers);
            out["jobs"] = json!(jobs);
        }
        out
    });
    json!({
        "money": core.treasury.balance,
        "people": core.agents.len(),
        "growth": growth,
        "dead": dead,
        "streets": streets,
        "waste_station": nearest_waste_station(core, Vector3::ZERO).is_some(),
        "jams": jams,
        "stranded": {
            "walkers": walkers,
            "waiting_for_home": core.agents.stranded_report().waiting_for_home,
            "junctions": stranded,
        },
        "burials": { "no_grave": no_grave, "not_fetched": not_fetched },
        "schooling": { "children": children, "jobs": jobs },
        "closing": closing,
        "loss": calls.loss.map(|(day, cost)| json!({ "day": day, "cost": cost })),
        "cut_off": calls.cut_off.map(|(count, at)| json!({ "count": count, "at": place(at) })),
        "shop": calls.shop.map(|(good, density)| json!({ "good": good, "density": density })),
    })
}
