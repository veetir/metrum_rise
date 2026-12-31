// SPDX-License-Identifier: GPL-3.0-or-later

//! How happy a home and the city are (`CIV-03`), for the page: the fields of the game's
//! `get_building_info_at` and `get_population_overview`.

use super::super::core::SimCore;
use serde_json::{Value, json};

/// The happiness of those who live in building `idx`: of several households the means.
/// O(households), on a card's own asking only.
pub(super) fn card(core: &SimCore, idx: usize, set: &mut impl FnMut(&str, Value)) {
    let home = core.home_happiness(idx);
    let Some(score) = home.score() else {
        return;
    };
    let causes: Vec<_> = home.causes().iter().map(|felt| json!([felt.word, felt.points])).collect();
    set("happiness", json!(score));
    set("happiness_direction", json!(home.direction()));
    set("happiness_causes", json!(causes));
    if let Some([served, bought]) = home.services() {
        set("services_served", json!(served));
        set("services_bought", json!(bought));
    }
    if let Some(limit) = core.happiness_to_rise(idx, &home) {
        set("happiness_to_rise", json!(limit));
    }
}

/// The city's figures by the last finished hour, `null` without families. O(1).
pub(super) fn city(core: &SimCore, out: &mut Value) {
    let city = core.demand.city_happiness(&core.households);
    let shown = city.shown().map(|[mean, unhappy]| [mean, unhappy, city.left]);
    for (at, key) in ["happiness", "unhappy_percent", "left_in_ten_days"].into_iter().enumerate() {
        out[key] = json!(shown.map(|all| all[at]));
    }
}
