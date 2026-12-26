// SPDX-License-Identifier: GPL-3.0-or-later

//! Garbage that builds up in a small town, and stays through a save (`docs/vehicles.md` "Garbage
//! collection"). How one building's bins fill is tested in `buildings/bin_fill.rs`.

use godot::prelude::Vector2;

use super::super::street_scene::place_explicit;
use super::SimCore;
use super::service_fleet::{DEPOT, STATION, put, town};
use crate::simulation::core::scheduler::SLOTS_PER_DAY;
use crate::simulation::zoning::ZoneType;

// Two workplaces of so many people, with bins as any other has them.
fn works(core: &mut SimCore) -> [usize; 2] {
    let placed = [(165.0, 6), (-180.0, 2)].map(|(z, workers)| {
        let i = put(core, DEPOT, z);
        let building = &mut core.allocator.buildings[i];
        (building.zone_type, building.worker_count) = (ZoneType::Commercial, workers);
        i
    });
    assert!(placed[0] != placed[1]);
    placed
}

fn days(core: &mut SimCore, count: u64) {
    for slot in 0..count * SLOTS_PER_DAY {
        if slot % SLOTS_PER_DAY == 0 {
            core.time.day_index += 1;
        }
        core.throw_garbage_away(slot);
    }
}

fn litres(core: &SimCore, i: usize) -> f32 {
    let garbage = core.saved_garbage();
    let store = garbage.stores.iter().find(|(k, _)| *k == i);
    store.map_or(0.0, |(_, store)| store.bins.iter().map(|bin| bin.litres).sum())
}

#[test]
fn a_street_nobody_looks_at_fills_the_same_way_every_time() {
    let run = || {
        let mut core = town();
        let works = works(&mut core);
        days(&mut core, 3);
        (works.map(|i| litres(&core, i)), core.saved_garbage())
    };
    let (filled, garbage) = run();
    assert!((filled[0] - 540.0).abs() < 0.1 && (filled[1] - 180.0).abs() < 0.1, "{filled:?}");
    assert_eq!(garbage, run().1);
}

#[test]
fn a_neighbour_that_goes_takes_only_its_own_garbage() {
    let mut core = town();
    let [first, second] = works(&mut core);
    days(&mut core, 1);
    let left = litres(&core, second);
    assert!(core.bulldoze_building(first));
    let garbage = core.saved_garbage();
    assert_eq!(garbage.stores.len(), 1);
    assert_eq!((garbage.stores[0].0, litres(&core, 0)), (0, left));
}

#[test]
fn a_save_keeps_the_garbage_and_one_without_gets_some() {
    let mut core = town();
    let [first, _] = works(&mut core);
    days(&mut core, 4);
    let key = core.building_key(first);
    core.garbage_of(first);
    core.empty_bin(key, 0);
    let bins = |core: &SimCore| -> Vec<_> {
        let stores = core.saved_garbage().stores;
        stores.into_iter().map(|(key, store)| (key, store.bins)).collect()
    };
    let saved = bins(&core);
    let path = std::env::temp_dir().join(format!("metrum_garbage_{}.sqlite", std::process::id()));
    let name = path.to_str().unwrap();
    core.save_game_settled(name, None).unwrap();
    core.load_game_internal(name).unwrap();
    assert_eq!(bins(&core), saved);
    // A save from before the garbage was kept still loads.
    let file = rusqlite::Connection::open(&path).unwrap();
    file.execute_batch("DROP TABLE garbage_bins; DROP TABLE garbage_sweep;").unwrap();
    drop(file);
    core.load_game_internal(name).unwrap();
    let _ = std::fs::remove_file(&path);
    assert_ne!(bins(&core), saved);
}

// How a saved city's garbage stands over two weeks: `METRUM_SERVICE_SAVE`, `METRUM_SERVICE_MODS`, and
// `METRUM_SERVICE_STATIONS`, how many waste stations are added; saved to `METRUM_SERVICE_OUT`.
#[test]
#[ignore = "manual look at a save: METRUM_SERVICE_SAVE, METRUM_SERVICE_MODS; release build"]
fn the_garbage_in_a_saved_city() {
    let var = |name: &str| std::env::var(name).unwrap_or_default();
    crate::debug::work::set_city_checks(false);
    let mut core = super::strand_dump::load(&var("METRUM_SERVICE_SAVE"), &var("METRUM_SERVICE_MODS"));
    core.prepare_site_queries();
    let spots: Vec<Vector2> = (core.allocator.buildings.iter())
        .flat_map(|b| {
            (0..16).map(|k| {
                let turn = Vector2::from_angle(k as f32 * std::f32::consts::TAU / 16.0);
                Vector2::new(b.center_x, b.center_y) + turn * 60.0
            })
        })
        .collect();
    for _ in 0..var("METRUM_SERVICE_STATIONS").parse().unwrap_or(0) {
        let placed = spots.iter().find_map(|&p| place_explicit(&mut core, STATION, p).ok());
        eprintln!("station {placed:?}");
    }
    let residents: u32 = core.households.households.iter().map(|h| u32::from(h.member_count)).sum();
    eprintln!("{} buildings, {residents} residents", core.allocator.buildings.len());
    eprintln!("a day is {} s", core.time.seconds_per_day);
    core.time.speed_multiplier = 1.0;
    let first = core.time.day_index;
    let mut day = 0;
    while core.time.day_index < first + 15 {
        if core.time.day_index != day {
            day = core.time.day_index;
            let seen = core.garbage_overview();
            let worst = seen.streets.first().map_or(0, |street| street.days);
            eprintln!(
                "day {day}: {} bins, {} full, {} overfull on {} streets, the worst {worst} days",
                seen.bins, seen.full, seen.overfull, seen.streets.len()
            );
        }
        core.step_frame(1.0 / 30.0);
    }
    let out = var("METRUM_SERVICE_OUT");
    if !out.is_empty() {
        core.save_game_settled(&out, None).unwrap();
    }
}
