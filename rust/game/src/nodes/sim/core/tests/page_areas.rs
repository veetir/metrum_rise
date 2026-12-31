// SPDX-License-Identifier: GPL-3.0-or-later

//! The page's questions about the land of a farm, a log landing and a mine (`headless/industry.rs`),
//! asked as the page asks them.

use super::forest_areas_fixtures::{landing_fixture, rectangle};
use crate::nodes::sim::headless::{City, Kind, Piece};
use crate::simulation::resources::DepositKind;
use godot::prelude::Vector2;
use serde_json::{Value, json};

fn ask(city: &mut City, question: Value) -> Value {
    serde_json::from_str(&city.ask(&question.to_string()).unwrap()).unwrap()
}

fn corners(polygon: &[Vector2]) -> Value {
    polygon.iter().map(|p| json!([p.x, p.y])).collect()
}

// The words of the newest piece of `kind` that waits.
fn piece(city: &mut City, kind: Kind) -> Option<Vec<u32>> {
    let mut words = None;
    while let Some(Piece { kind: next, words: new, .. }) = city.piece() {
        if next == kind {
            words = Some(new);
        }
    }
    words
}

fn city() -> (City, f32) {
    let (mut core, _, _, back) = landing_fixture();
    core.benchmark_mode = false;
    core.treasury.balance = 1.0e6;
    core.resource_deposits.paint_circle_world(DepositKind::Coal, 200.0, 300.0, 250.0, 500);
    core.resource_deposits.paint_circle_world(DepositKind::Peat, 200.0, 300.0, 50.0, 1_000);
    core.finalize_network_render_products();
    (City::of(core, [0.0, 0.0, 0.0, 0.0, -0.8, 400.0]).unwrap(), back)
}

fn placed(city: &mut City, asset: &str, x: f32) -> Value {
    let said = ask(city, json!(["building_place", asset, x, 8.0]));
    assert_eq!(said["placed"], true, "{said}");
    assert_eq!(said["area"]["lot"].as_array().unwrap().len(), 4);
    said["area"]["id"].clone()
}

#[test]
fn a_farms_field_is_priced_built_changed_and_given_up_from_the_page() {
    let (mut city, back) = city();
    let list = ask(&mut city, json!(["buildings"]));
    let class = |id: &str| {
        let all = list.as_array().unwrap();
        all.iter().find(|b| b["id"] == id).map(|b| b["class"].clone()).unwrap_or_default()
    };
    assert_eq!(
        [class("test:field_test"), class("test:landing_test"), class("test:mine_test")],
        ["field", "forest", "extractor"]
    );

    let id = placed(&mut city, "test:field_test", 200.0);
    let field = rectangle(150.0, back, 250.0, 300.0);
    let small = ask(&mut city, json!(["area_quote", id, corners(&field[..3].iter().map(|p| *p * 0.1).collect::<Vec<_>>())]));
    assert_eq!(small["good"], false);
    assert!(!small["why"].as_str().unwrap().is_empty());
    let quote = ask(&mut city, json!(["area_quote", id, corners(&field), true]));
    assert_eq!((&quote["good"], &quote["area"]), (&json!(true), &json!(75_000.0)), "{quote}");
    assert_eq!(quote["roads"], Value::Null, "a field needs no road");
    assert!(quote["price"].as_f64().unwrap() > 0.0);

    piece(&mut city, Kind::Worked);
    let built = ask(&mut city, json!(["area_build", id, corners(&field)]));
    assert_eq!(built["good"], true, "{built}");
    let words = piece(&mut city, Kind::Worked).expect("the field is drawn");
    assert_eq!(words[..3], [1, 1, 4]);
    assert_eq!(f32::from_bits(words[7]), 150.0);
    assert_eq!(ask(&mut city, json!(["area_drop", id])), false, "it has its field");

    let card = ask(&mut city, json!(["get_building_info_at", 200.0, 8.0]));
    assert_eq!(card["building_id"], id);
    assert_eq!(card["field_polygon"], corners(&field));
    let land = card["land"].as_array().unwrap();
    assert_eq!(land.len(), 2, "its lot and its field: {land:?}");
    assert!(land.iter().all(|outline| outline.as_array().unwrap().len() == 4), "{land:?}");
    let wider = rectangle(150.0, back, 280.0, 300.0);
    let changed = ask(&mut city, json!(["area_change", id, corners(&field), corners(&wider)]));
    assert_eq!(changed["good"], true, "{changed}");
    let stale = ask(&mut city, json!(["area_change", id, corners(&field), corners(&field)]));
    assert_eq!(stale["good"], false, "it is not as the page saw it");
    let card = ask(&mut city, json!(["get_building_info_at", 200.0, 8.0]));
    assert_eq!(card["field_area_m2"], 84_000.0);

    let id = placed(&mut city, "test:field_test", 300.0);
    assert_eq!(ask(&mut city, json!(["area_drop", id])), true);
    let gone = ask(&mut city, json!(["area_quote", id, corners(&field)]));
    assert_eq!(gone["good"], false);
}

#[test]
fn a_far_forest_is_offered_its_roads_and_built_with_them() {
    let (mut city, back) = city();
    let card = ask(&mut city, json!(["get_building_info_at", -300.0, 8.0]));
    assert_eq!((&card["field_resource"], &card["field_has_site"]), (&json!("logs"), &json!(false)));
    let id = placed(&mut city, "test:landing_test", -200.0);
    let area = rectangle(-380.0, back, 400.0, 700.0);
    let quote = ask(&mut city, json!(["area_quote", id, corners(&area)]));
    assert!(quote["why"].as_str().unwrap().contains("more than 400 m from a road"), "{quote}");
    let quote = ask(&mut city, json!(["area_quote", id, corners(&area), true]));
    assert_eq!((&quote["good"], &quote["roads"]["good"]), (&json!(true), &json!(true)), "{quote}");
    assert!(quote["roads"]["say"].as_str().unwrap().starts_with("Builds "));
    assert!(quote["forest"].is_string());
    let built = ask(&mut city, json!(["area_build", id, corners(&area), true]));
    assert_eq!(built["good"], true, "{built}");
    let card = ask(&mut city, json!(["get_building_info_at", -200.0, 8.0]));
    assert_eq!(card["field_has_site"], true);
    assert_eq!(card["log_pile"], "0.0 t");
    assert!(ask(&mut city, json!(["area_quote", id, corners(&area), true]))["roads"].is_null());
}

#[test]
fn coal_and_peat_are_shown_and_a_pit_is_dug_where_coal_lies() {
    let (mut city, back) = city();
    let words = piece(&mut city, Kind::Deposits).expect("the map has coal");
    assert_eq!(words.len() as u32, 4 + words[2] * words[3]);
    let most = |shift: u32| words[4..].iter().map(|word| word >> shift & 255).max();
    assert_eq!((most(0), most(8)), (Some(128), Some(255)));
    let id = placed(&mut city, "test:mine_test", 200.0);
    let pit = rectangle(150.0, back, 250.0, 300.0);
    let built = ask(&mut city, json!(["area_build", id, corners(&pit)]));
    assert_eq!(built["good"], true, "{built}");
    assert_eq!(piece(&mut city, Kind::Worked).unwrap()[..2], [1, 2]);
    let card = ask(&mut city, json!(["get_building_info_at", 200.0, 8.0]));
    assert_eq!(card["extractor_available_reserve_units"], card["extractor_total_reserve_units"]);
    assert!(card["extractor_total_reserve_units"].as_f64().unwrap() > 0.0);
}

#[test]
fn a_building_is_tried_right_after_a_road_while_the_city_is_paused() {
    let (mut city, _) = city();
    ask(&mut city, json!(["road_draw", "builtin:road_2l", "straight", true, true, 0, 0, false, false]));
    let mut built = false;
    for x in [50.0, 350.0] {
        for step in ["road_at", "road_press", "road_release"] {
            let said = ask(&mut city, json!([step, x, 500.0, 500.0, 0.0, -1.0, 0.0, false, false]));
            built |= said["built"] == true;
        }
    }
    assert!(built, "the road is built");
    let said = ask(&mut city, json!(["building_at", "test:field_test", 200.0, 510.0]));
    assert!(said["good"].is_boolean(), "{said}");
}
