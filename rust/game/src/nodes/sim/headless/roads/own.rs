// SPDX-License-Identifier: GPL-3.0-or-later

//! The player's own road types (`ROAD-101`) for the page: a layout checked as the road builder
//! has it, and the types themselves, which the page keeps between visits and hands over.

use super::super::super::road_tool::wording::{ReasonFacts, reason_text};
use super::Roads;
use crate::simulation::network::graph::{MedianStyle, RoadMedian};
use crate::simulation::network::road_types::library::check_type;
use crate::simulation::network::road_types::{
    BUILTIN_ROAD_TYPES, DEFAULT_SPEED_KMH, RoadPart, RoadType, RoadTypePockets, RoadTypeRefusal, clean_name, cost,
    layout_widths, same_name, suggested_name,
};
use crate::simulation::network::types::EdgeClass;
use serde_json::{Value, json};

// A part as the page has it: `lane` with `ahead`, `parking`, `median` with `style` and `wide`,
// `walk` at a road's end or `path` alone, both with `wide` and `cycling`.
fn part(told: &Value) -> Option<RoadPart> {
    let on = |key: &str| told.get(key).and_then(Value::as_bool).unwrap_or(false);
    let width_m = || Some(told.get("wide")?.as_f64()? as f32);
    Some(match told.get("kind")?.as_str()? {
        "lane" => RoadPart::CarLane { forward: on("ahead") },
        "parking" => RoadPart::Parking,
        "median" => {
            let style = i32::try_from(told.get("style")?.as_i64()?).ok().and_then(MedianStyle::from_code)?;
            RoadPart::Median(RoadMedian { style, width_m: width_m()? })
        }
        "walk" => RoadPart::Sidewalk { width_m: width_m()?, cycling: on("cycling") },
        "path" => RoadPart::Footpath { width_m: width_m()?, cycling: on("cycling") },
        _ => return None,
    })
}

// The type the page tells of; its verdict says why it cannot be built.
fn read(told: &Value) -> RoadType {
    let word = |key: &str| told.get(key).and_then(Value::as_str).unwrap_or_default().to_string();
    let on = |key: &str| told.get(key).and_then(Value::as_bool).unwrap_or(false);
    let list = told.get("parts").and_then(Value::as_array).map_or(&[][..], Vec::as_slice);
    let parts: Option<Vec<_>> = list.iter().map(part).collect();
    let pockets = RoadTypePockets { left: on("left"), right: on("right"), ..Default::default() };
    let speed = told.get("speed").and_then(Value::as_i64).unwrap_or(DEFAULT_SPEED_KMH.into());
    let checked = (parts.as_deref())
        .ok_or_else(|| RoadTypeRefusal::new("layout_unknown_part", ""))
        .and_then(|parts| Ok(check_type(parts, speed)?))
        .and_then(|(section, speed)| match pockets.fits(&section) {
            Ok(()) => Ok((section, speed)),
            Err(reason) => Err(RoadTypeRefusal::new(reason, "")),
        });
    RoadType {
        id: word("id"),
        name: word("name"),
        builtin: false,
        parts: parts.unwrap_or_default(),
        speed_kmh: checked.as_ref().map_or(0, |&(_, speed)| speed),
        zoning: on("zoning"),
        street_lights: on("lights"),
        gravel: false,
        verdict: checked.map(|(section, _)| section),
        pockets,
    }
}

impl Roads {
    /// Every road type: the game's, then the player's.
    pub(super) fn types(&self) -> Vec<RoadType> {
        BUILTIN_ROAD_TYPES.iter().map(RoadType::from_builtin).chain(self.own.iter().cloned()).collect()
    }

    /// Answers `["road_check", type]` with what a type of the player's is, and `["road_own",
    /// types]`, which takes them for all it has, with that of each.
    pub(super) fn own(&mut self, question: &[Value]) -> Value {
        let told = question.get(1).unwrap_or(&Value::Null);
        if question.first().and_then(Value::as_str) == Some("road_check") {
            return self.verdict(&read(told));
        }
        self.own = told.as_array().map_or_else(Vec::new, |types| types.iter().map(read).collect());
        self.own.iter().map(|kind| self.verdict(kind)).collect()
    }

    fn verdict(&self, kind: &RoadType) -> Value {
        let words = |reason: &str| {
            reason_text(reason, &ReasonFacts::default()).unwrap_or_else(|| "This road cannot be built".into())
        };
        let types = self.types();
        let taken = |name: &str| types.iter().any(|other| other.id != kind.id && same_name(&other.name, name));
        let name = clean_name(&kind.name).and_then(|name| if taken(name) { Err("name_taken") } else { Ok(()) });
        let (widths, _, wide) = layout_widths(&kind.parts);
        let weight = |section| cost::road_weight(section, kind.speed_kmh, EdgeClass::Standard, false);
        json!({
            "why": kind.verdict.as_ref().err().map(|refusal| words(refusal.reason)),
            "misnamed": name.err().map(words),
            "called": kind.usable().map(|section| suggested_name(section, kind.pockets, taken)),
            "widths": widths,
            "wide": wide,
            "price": kind.usable().map(|section| cost::build_per_m(weight(section))),
            "upkeep": kind.usable().map(|section| cost::upkeep_per_m_day(weight(section))),
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn boulevard(id: &str, name: &str) -> Value {
        let walk = |cycling: bool| json!({ "kind": "walk", "wide": 3.5, "cycling": cycling });
        let lane = |ahead: bool| json!({ "kind": "lane", "ahead": ahead });
        let median = json!({ "kind": "median", "style": 2, "wide": 3.0 });
        json!({ "id": id, "name": name, "speed": 40, "zoning": true, "lights": true,
            "parts": [walk(false), { "kind": "parking" }, lane(false), median, lane(true), lane(true), walk(true)] })
    }

    // The page's parts become the layout they name, and its types stand beside the game's.
    #[test]
    fn the_players_types_are_read_and_kept() {
        let mut roads = Roads::default();
        let answer = roads.own(&[json!("road_own"), json!([boulevard("own:1", "Boulevard")])]);
        assert_eq!((&answer[0]["why"], &answer[0]["misnamed"]), (&Value::Null, &Value::Null));
        assert_eq!(answer[0]["widths"].as_array().unwrap().len(), 7);
        let types = roads.types();
        assert_eq!(types.len(), BUILTIN_ROAD_TYPES.len() + 1);
        let section = types.last().unwrap().usable().unwrap();
        assert_eq!((section.fwd_lanes, section.bkw_lanes), (2, 1));
        assert!(section.median.is_some_and(|median| median.is_raised() && median.width_m == 3.0));
        assert_eq!((section.parking.left, section.parking.right), (true, false));
        assert_eq!(roads.own(&[json!("road_own"), json!([])]), json!([]));
        assert_eq!(roads.types().len(), BUILTIN_ROAD_TYPES.len());
    }

    // A check says what is wrong in the player's words, of the layout and of the name apart.
    #[test]
    fn a_check_says_what_is_wrong() {
        let mut roads = Roads::default();
        roads.own(&[json!("road_own"), json!([boulevard("own:1", "Boulevard")])]);
        let mut check = |told: Value| roads.own(&[json!("road_check"), told]);
        assert_eq!(check(boulevard("own:1", "Boulevard"))["misnamed"], Value::Null, "its own name is free to it");
        assert!(check(boulevard("own:2", "boulevard"))["misnamed"].is_string());
        assert!(check(boulevard("own:2", ""))["misnamed"].is_string());
        let mut bare = boulevard("own:2", "Bare");
        bare["parts"] = json!([{ "kind": "walk", "wide": 2.0 }]);
        let answer = check(bare);
        assert_eq!(answer["why"], "A road needs at least one car lane");
        assert_eq!((&answer["price"], &answer["called"]), (&Value::Null, &Value::Null));
        let mut odd = boulevard("own:2", "Odd");
        odd["parts"] = json!([{ "kind": "rail" }]);
        assert!(check(odd)["why"].is_string());
    }
}
