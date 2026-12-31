// SPDX-License-Identifier: GPL-3.0-or-later

//! What the page's cards and its economy window ask, by the names of the game's own functions
//! and with the fields the page shows of their answers (`src/ui/cards/source.ts` and
//! `src/ui/economy/source.ts` there).

use super::bins;
use super::happiness;
use super::industry;
use super::jobs;
use super::land;
use super::news::news;
use super::orders;
use super::pieces::Pieces;
use super::placing;
use super::roads::Roads;
use super::weather;
use super::zoning::Zoning;
use crate::nodes::sim::core::SimCore;
use crate::nodes::sim::render::agent_inspection::{
    agent_position, building_kind, building_name, carrier_label, mode_label, pick_agent, route_lines,
    transit_label,
};
use crate::nodes::sim::render::chimney_smoke::{HOME_DAYS, HOME_HOURS};
use crate::nodes::simulation_node::asset_api::{business_status, replenishment_label};
use crate::nodes::simulation_node::economy_api::fiscal_policy_control_impact;
use crate::nodes::simulation_node::hearse_api::leave_for_player;
use crate::simulation::buildings::allocator::LandKind;
use crate::simulation::economy::agents::ages::age_on;
use crate::simulation::economy::city_books::DailyBudgetLedgerEntry;
use crate::simulation::economy::definitions::{
    EconomyProfileRuntime, load_runtime_economy_catalog, load_runtime_economy_tuning,
};
use crate::simulation::economy::graveyards::LeftBecause;
use crate::simulation::economy::households::{
    REPLENISHMENT_STABLE, building_operation_factors, filled_jobs_by_level, household_ages,
    local_utility_service_costs, school_has_staff,
};
use crate::simulation::work_area::profile_kind_uses_explicit_work_area;
use crate::simulation::zoning::ZoneType;
use godot::builtin::Vector3;
use serde_json::{Map, Value, json};

const INSPECTED_HOUSEHOLDS: usize = 12;

/// Answers `question`, `[name, argument...]`; `null` when there is nothing to say.
pub(super) fn answer(core: &mut SimCore, roads: &mut Roads, zoning: &mut Zoning, pieces: &mut Pieces, areas: &mut industry::Areas, question: &str) -> Result<Value, String> {
    let question: Vec<Value> = serde_json::from_str(question).map_err(|e| e.to_string())?;
    // A road just built may still hold the parcels, and no frame takes them back while the city is paused.
    core.adopt_book_and_seal_take();
    let word = |at: usize| question.get(at).and_then(Value::as_str).unwrap_or_default();
    let number = |at: usize| question.get(at).and_then(Value::as_f64).unwrap_or(f64::NAN) as f32;
    Ok(match word(0) {
        "get_building_info_at" => building(core, number(1), number(2)),
        "pick_debug_agent" => pick(core, Vector3::new(number(1), 0.0, number(2)), number(3)),
        "get_agent_inspection" => agent(core, question.get(1).and_then(Value::as_u64)),
        "get_economy_overview" => economy(core),
        "get_population_overview" => population(core),
        "get_education_overview" => education(core),
        "get_schooling_warnings" => {
            let [children, jobs] = core.households.schooling.warnings();
            json!({ "children": children, "jobs": jobs })
        }
        "set_economy_service_funding" => json!(core.set_service_funding(word(1), number(2))),
        "set_economy_policy_value" => json!(core.set_fiscal_policy_value(word(1), number(2))),
        "get_bulldoze_target_at" => orders::bulldoze_target(core, number(1), number(2)),
        "bulldoze_at" => orders::bulldoze(core, roads, number(1), number(2)),
        "get_city_news" => news(core),
        "set_player_is_told_of_dead" => {
            let is_told = question.get(1).and_then(Value::as_bool).ok_or("told or not?")?;
            leave_for_player(core, LeftBecause::IsTold, is_told);
            json!(true)
        }
        "buildings" => placing::list(core),
        "building_at" => placing::preview(core, word(1), number(2), number(3)),
        "building_place" => placing::place(core, word(1), number(2), number(3)),
        "player_here" => {
            orders::player_here(core, &question);
            json!(true)
        }
        "undo_action" => orders::undo(core, roads, false),
        "redo_action" => orders::undo(core, roads, true),
        name if name.starts_with("area_") => areas.answer(core, roads, &question)?,
        name if name.starts_with("job_") => jobs::answer(core, &question)?,
        name if name.starts_with("mark_") => roads.mark(core, &question)?,
        name if name.starts_with("edge_") => roads.change(core, &question)?,
        name if name.starts_with("junction_") => roads.junction(core, &question)?,
        name if name.starts_with("road_") => roads.answer(core, &question)?,
        name if ["land_", "plant_", "hedge_", "type_"].iter().any(|tool| name.starts_with(tool)) => {
            land::answer(core, roads, pieces, &question)?
        }
        name if name.starts_with("weather_") => weather::answer(core, &question)?,
        name if name.starts_with("zone_") => zoning.answer(core, &question)?,
        "get_environment_view" => json!(core.environment_page(number(1) as i32)),
        "get_home_smoke_hours" => json!({ "days": HOME_DAYS, "hours": HOME_HOURS }),
        name => return bins::answer(core, &question)?.ok_or_else(|| format!("no such question: {name}")),
    })
}

fn economy(core: &SimCore) -> Value {
    let latest = core.budget_history.back().copied().unwrap_or(DailyBudgetLedgerEntry {
        day_index: core.time.day_index,
        treasury: core.treasury.balance,
        ..Default::default()
    });
    let funding = core.service_policy.electricity_funding;
    let status = match latest {
        _ if latest.power_unmet > 0.01 => "shortage",
        _ if latest.power_produced > 0.01 => "stable",
        _ => "inactive",
    };
    let controls = core.fiscal_policy.controls();
    let values: Map<String, Value> =
        controls.iter().map(|control| (control.id.into(), json!(control.value))).collect();
    let controls: Vec<Value> = (controls.iter())
        .map(|control| {
            let (field, label, kind) = fiscal_policy_control_impact(control.id);
            json!({
                "id": control.id, "label": control.label, "group": control.group,
                "unit": control.unit.as_str(), "value": control.value, "min": control.min,
                "max": control.max, "step": control.step,
                "impact_field": field, "impact_label": label, "impact_kind": kind,
            })
        })
        .collect();
    json!({
        "current_day": core.time.day_index,
        "treasury": core.treasury.balance,
        "history": core.budget_history,
        "latest": latest,
        "policy": { "electricity": funding },
        "fiscal_policy": values,
        "fiscal_policy_controls": controls,
        "services": [{
            "id": "electricity", "name": "Electricity", "funding": funding,
            "coverage": latest.power_coverage, "produced": latest.power_produced,
            "consumed": latest.power_consumed, "unmet": latest.power_unmet,
            "active": latest.power_produced > 0.0 && latest.power_consumed > 0.0,
            "status": status,
        }],
    })
}

fn population(core: &SimCore) -> Value {
    let day = core.time.day_index;
    let now = core.households.population_overview(
        &core.agents,
        &core.allocator,
        day,
        core.fiscal_policy.food_aid_days,
    );
    let yesterday = &core.households.last_day_totals;
    let in_city = core.households.graveyards.buried_yesterday(day);
    let mut out = json!({
        "children": now.children, "adults": now.adults, "elders": now.elders,
        "mean_age": now.mean_age(), "born": yesterday.born, "died": yesterday.died,
        "buried_in_city": in_city, "buried_outside": yesterday.died.saturating_sub(in_city),
        "arrived": yesterday.arrived, "departed": yesterday.departed,
        "came_of_age": yesterday.came_of_age, "retired": yesterday.retired,
        "households": now.households, "on_food_aid": now.on_food_aid,
    });
    happiness::city(core, &mut out);
    out
}

fn education(core: &SimCore) -> Value {
    let page = core.households.education_overview(
        &core.agents,
        &core.allocator,
        core.demand.runtime_catalog(),
        core.time.day_index,
    );
    let labour = core.demand.labour_by_schooling;
    json!({
        "school_places": page.schools.places, "pupils": page.schools.enrolled,
        "school_age": page.population.school_age,
        "university_places": page.universities.places, "students": page.universities.enrolled,
        "university_refused": core.households.schooling.yesterday.university,
        "adults": page.population.adults_by_schooling, "open_jobs": labour.jobs,
        "jobless": labour.jobless, "unfillable_jobs": labour.jobs_nobody_may_hold(),
    })
}

/// The render id of the agent on a road nearest `at`, who is inspected from now on, or `null`.
fn pick(core: &mut SimCore, at: Vector3, radius: f32) -> Value {
    let lanes = &core.transit_network.lane_system;
    let found = pick_agent(&core.region_graph, lanes, &core.agents, at, radius);
    json!(found.and_then(|idx| core.agents.inspect_agent(idx)))
}

fn agent(core: &mut SimCore, id: Option<u64>) -> Value {
    core.prepare_site_queries();
    let Some((id, idx)) = id.and_then(|id| Some((id, core.agents.inspected_agent_index(id)?)))
    else {
        return Value::Null;
    };
    let trouble = (core.agents.inspected_agent_trouble(id))
        .map(|trouble| json!([trouble.reason, trouble.place]));
    let agents = &core.agents;
    let age = age_on(agents.birth_day[idx], core.time.day_index);
    let at = agent_position(core, idx);
    let mut out = json!({
        "render_id": id,
        "mode": mode_label(agents.transit_mode[idx]),
        "state": transit_label(agents.transit[idx]),
        "carrier": carrier_label(agents.vehicle_type[idx], agents.freight_shipment_id[idx]),
        "age": age.map_or(-1, i64::from),
        "education": age.map_or(-1, |_| i64::from(agents.education[idx])),
        "path_index": agents.current_path_index[idx],
        "path_length": agents.current_path[idx].len(),
        "remaining_m": route_lines(core, idx).remaining_m,
        "at": [at.x, at.y, at.z],
    });
    for (key, building) in [
        ("home", agents.home_building[idx]),
        ("work", agents.work_building[idx]),
        ("school", agents.school_building[idx]),
        ("destination", agents.target_building[idx]),
        ("inside", agents.current_building[idx]),
    ] {
        if let Some(b) = core.allocator.buildings.get(building) {
            let (name, kind) = (building_name(core, &b.asset_id), building_kind(core, b));
            out[key] = json!({ "id": building, "name": name, "kind": kind, "at": [b.center_x, b.center_y] });
        }
    }
    if let Some(trouble) = trouble {
        out["trouble"] = trouble[0].clone();
        out["trouble_place"] = trouble[1].clone();
    }
    out
}

/// The outlines of the land building `idx` holds, in metres: what the page lights when its card
/// is open. The game's inspector takes the same land (`asset_api.rs`).
fn held(core: &SimCore, idx: usize) -> Value {
    let mut land = core.allocator.land_of(idx, core.config.zone_cell_m);
    if let LandKind::Built(id) = core.allocator.buildings[idx].parcel_id.kind()
        && let Some(parcel) = core.parcels.built().get(id)
    {
        land.push(parcel.polygon.clone());
    }
    let metres = |mm: i64| mm as f64 / 1000.0;
    let outline = |polygon: &Vec<[i64; 2]>| -> Vec<[f64; 2]> {
        polygon.iter().map(|&[x, z]| [metres(x), metres(z)]).collect()
    };
    json!(land.iter().map(outline).collect::<Vec<_>>())
}

fn building(core: &mut SimCore, x: f32, z: f32) -> Value {
    let Some(idx) = core.allocator.nearest_building_idx_at(x, z, core.config.zone_cell_m) else {
        return Value::Null;
    };
    let garbage = core.garbage_card(idx);
    let b = &core.allocator.buildings[idx];
    let catalog = core.demand.runtime_catalog();
    let profile = catalog.profile_by_runtime_id(b.economy_profile_runtime_id);
    let handle = core.allocator.building_handles.handle(idx).to_bits();
    let usage = b.recent_electricity;
    let used = usage.workplace.consumed_kwh + usage.residential.consumed_kwh;
    let local = usage.workplace.local_kwh + usage.residential.local_kwh;
    let mut out = json!({
        "asset_display_name": building_name(core, &b.asset_id),
        "zone_type": building_kind(core, b),
        "level": b.level,
        "center_x": b.center_x, "center_z": b.center_y,
        "broken": b.broken, "economy_broken": b.economy_broken, "is_deserted": b.is_deserted,
        "pending_redevelopment": b.pending_redevelopment,
        "rezone_grace_days": b.rezone_grace_days_remaining,
        "under_construction": b.is_under_construction(),
        "construction_remaining_hours": b.construction_hours_left(core.time.absolute_slot()),
        "construction_progress": b.construction_progress(core.construction_clock_slots()),
        "budget_distress": b.budget_distress,
        "household_capacity": core.allocator.household_capacity(idx),
        "worker_count": b.worker_count,
        "worker_capacity": core.allocator.worker_capacity_with_catalog(idx, catalog),
        "operating_budget": b.operating_budget,
        "electricity_consumption_kwh": used,
        "electricity_local_kwh": local,
        "electricity_imported_kwh": (used - local).max(0.0),
        "parking_valid_places": core.parking.building_place_count(handle),
        "parking_rejected": core.parking_rejections(idx),
        "inventory": inventory(core, idx),
        "land": held(core, idx),
    });
    let mut set = |key: &str, value: Value| out[key] = value;
    if let (Ok(catalog), Ok(tuning)) = (load_runtime_economy_catalog(), load_runtime_economy_tuning())
    {
        let price = local_utility_service_costs(&catalog)[0];
        let owa = tuning.owa_import_price_multiplier;
        let bill = usage.workplace.bill(price, owa).total() + usage.residential.bill(price, owa).total();
        set("electricity_cost", json!(bill));
    }
    industry::card(core, idx, &mut set);
    if let Some((usable, bays, reasons)) = core.dock_lines(idx) {
        set("dock_usable", json!(usable));
        set("dock_bays", json!(bays));
        set("dock_rejected", json!(reasons));
    }
    if let Some((bins, full, days, spilled)) = garbage {
        set("garbage_bins", json!(bins));
        set("garbage_full", json!(full));
        set("garbage_days", json!(days.map_or(-1, i64::from)));
        set("garbage_spilled", json!(spilled));
    }
    if b.zone_type == ZoneType::Residential
        || core.allocator.registry.is_field_producer_asset(&b.asset_id)
    {
        households(core, idx, &mut set);
        happiness::card(core, idx, &mut set);
    }
    if b.zone_type != ZoneType::Residential
        && let Some(profile) = profile
    {
        business(core, idx, profile, &mut set);
    }
    out
}

fn inventory(core: &SimCore, idx: usize) -> Vec<Value> {
    let b = &core.allocator.buildings[idx];
    let catalog = core.demand.runtime_catalog();
    let profile = catalog.profile_by_runtime_id(b.economy_profile_runtime_id);
    let scale = match profile {
        Some(profile) if profile_kind_uses_explicit_work_area(profile.kind) => b.work_area_scale,
        _ => 1.0,
    };
    (b.resource_inventory.iter().enumerate())
        .filter_map(|(slot, &amount)| {
            let id = (slot + 1) as u16;
            let input = profile.and_then(|profile| profile.input_port(id));
            // Empty stocks of what it uses stay, so that a shortage is seen.
            if amount <= 0.001 && input.is_none() {
                return None;
            }
            let unit = catalog.resource_measure(id).map_or("", |measure| measure.unit.symbol());
            let name = catalog.resource_id_for_runtime_id(id).unwrap_or("unknown");
            let mut stock = json!({ "name": name, "unit": unit, "amount": amount });
            if let Some(input) = input {
                stock["daily_input_units"] = json!(input.units_per_day * scale);
            }
            Some(stock)
        })
        .collect()
}

// O(households), on a card's own asking only.
fn households(core: &SimCore, idx: usize, set: &mut impl FnMut(&str, Value)) {
    let homes: Vec<_> = (core.households.households.iter().enumerate())
        .filter(|(_, household)| household.home_building_id == idx)
        .collect();
    let sum = |of: fn(&_) -> f32| homes.iter().map(|&(_, household)| of(household)).sum::<f32>();
    let least = |of: fn(&_) -> f32| {
        let least = homes.iter().map(|&(_, household)| of(household)).fold(f32::INFINITY, f32::min);
        if least.is_finite() { least } else { 0.0 }
    };
    let people = |of: fn(&_) -> i32| homes.iter().map(|&(_, household)| of(household)).sum::<i32>();
    let count = homes.len().max(1) as f32;
    let budget = sum(|household| household.budget);
    set("household_count", json!(homes.len()));
    set("adult_count", json!(people(|household| household.adult_count as i32)));
    set("child_count", json!(people(|household| household.child_count as i32)));
    set("elder_count", json!(people(|household| household.elder_count as i32)));
    set("household_budget_total", json!(budget));
    set("household_budget_avg", json!(budget / count));
    set("household_budget_min", json!(least(|household| household.budget)));
    set("household_power_arrears", json!(sum(|household| household.power_arrears.total())));
    set("household_stock_total", json!(sum(|household| household.stock)));
    set("household_stock_days_avg", json!(sum(|household| household.stock_days) / count));
    set("household_stock_days_min", json!(least(|household| household.stock_days)));
    let states: Vec<u8> = homes.iter().map(|(_, household)| household.replenishment_state).collect();
    let restocking = states.iter().filter(|&&state| state != REPLENISHMENT_STABLE).count();
    set("household_replenishment_active", json!(restocking));
    let word = match states.first() {
        None => "-",
        Some(first) if states.iter().any(|state| state != first) => "Mixed",
        Some(&first) => replenishment_label(first),
    };
    set("household_replenishment_state", json!(word));
    if core.allocator.buildings[idx].zone_type == ZoneType::Residential {
        let ages: Vec<_> = (homes.iter().take(INSPECTED_HOUSEHOLDS))
            .map(|&(id, _)| household_ages(id, &core.agents, core.time.day_index))
            .collect();
        set("household_ages", json!(ages));
    }
}

fn business(
    core: &SimCore,
    idx: usize,
    profile: &EconomyProfileRuntime,
    set: &mut impl FnMut(&str, Value),
) {
    let b = &core.allocator.buildings[idx];
    let catalog = core.demand.runtime_catalog();
    let factors = building_operation_factors(catalog, b, profile);
    let staffed = school_has_staff(catalog, b);
    set("business_summary", json!(true));
    set("business_status", json!(business_status(b, profile, &factors, staffed)));
    set("business_profit_today", json!(b.operating_budget - b.profit_tax_budget_baseline));
    set("business_profit_yesterday", json!(b.last_day_profit));
    set("business_production_ratio", json!(factors.throughput_factor));
    let funded = factors.active_worker_capacity.min(b.funded_job_capacity);
    let by_census = profile.full_crew_residents.is_some()
        || profile.school.is_some()
        || filled_jobs_by_level(b, profile, funded).is_some();
    let open = if by_census { funded } else { factors.active_worker_capacity };
    set("business_active_worker_capacity", json!(open));
}
