// SPDX-License-Identifier: GPL-3.0-or-later

//! The weather the page draws, and the player's choice of it.

use crate::nodes::sim::core::SimCore;
use crate::simulation::core::weather::{WeatherScenario, WeatherState};
use serde_json::{Value, json};

/// A frame's weather, as `WeatherSample` tells it. The web version hands it on as it lies in memory.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Weather {
    /// -1 while the schedule moves it, else the index of the weather the player chose.
    pub chosen: i32,
    /// World x, z added to a place before looking up the clouds.
    pub clouds: [f32; 2],
    /// Share of the sky they take, and how thick they are.
    pub coverage: f32,
    /// Vertical optical depth of a dense cloud.
    pub depth: f32,
    /// As `clouds`, for the high ice.
    pub high: [f32; 2],
    /// Share of the sky the high ice takes.
    pub high_cover: f32,
    /// The wind's own seconds: they stand while paused and never run faster than at 1x.
    pub clock: f32,
    /// Where the wind blows towards, times its speed over a fair day's.
    pub wind: [f32; 2],
    /// 0 dry, 1 a downpour.
    pub rain: f32,
    /// 1 while the ground stays wet after a shower the player chose.
    pub after_rain: f32,
}

pub(super) fn now(weather: &WeatherState) -> Weather {
    let sample = weather.sample();
    Weather {
        chosen: if sample.automatic { -1 } else { weather.target().index().into() },
        clouds: sample.cloud_origin_m,
        coverage: sample.cloud_coverage,
        depth: sample.cloud_optical_depth,
        high: sample.high_origin_m,
        high_cover: sample.high_cover,
        clock: sample.wind_clock_s,
        wind: sample.wind_direction.map(|way| way * sample.wind_strength),
        rain: sample.rain,
        after_rain: sample.after_rain.into(),
    }
}

/// `["weather_choose", index]` holds that weather, `["weather_automatic"]` gives it back to the
/// schedule: `set_weather_scenario` and `set_weather_automatic` of the game.
pub(super) fn answer(core: &mut SimCore, question: &[Value]) -> Result<Value, String> {
    match question[0].as_str() {
        Some("weather_choose") => {
            let index = question.get(1).and_then(Value::as_u64).and_then(|index| u8::try_from(index).ok());
            let scenario = index.and_then(WeatherScenario::from_index).ok_or("no such weather")?;
            core.weather.choose(scenario, 0.0);
        }
        Some("weather_automatic") => core.weather.set_automatic(true),
        _ => return Err(format!("no such question: {}", question[0])),
    }
    Ok(json!(true))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::nodes::sim::headless::ask;
    use crate::simulation::core::config::WorldConfig;

    #[test]
    fn a_chosen_weather_holds_until_the_schedule_has_it_back() {
        let mut core = SimCore::new(WorldConfig::default());
        assert_eq!(now(&core.weather).chosen, -1);
        ask(&mut core, r#"["weather_choose", 3]"#).unwrap();
        core.weather.advance_scheduled(1.0e6, 60.0);
        let storm = now(&core.weather);
        assert_eq!((storm.chosen, storm.rain, storm.after_rain), (3, 1.0, 0.0));
        ask(&mut core, r#"["weather_choose", 5]"#).unwrap();
        let after = now(&core.weather);
        assert_eq!((after.rain, after.after_rain), (0.0, 1.0));
        ask(&mut core, r#"["weather_automatic"]"#).unwrap();
        assert_eq!(now(&core.weather).chosen, -1);
        assert!(ask(&mut core, r#"["weather_choose", 6]"#).is_err());
    }
}
