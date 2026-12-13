// SPDX-License-Identifier: GPL-3.0-or-later

//! `biomes WORLD`: a world definition's biome map as a new game resolves it (`VEG-41`): a row
//! per class with its samples, share and authored samples (from the world definition's open
//! data), and with `--png FILE` the map drawn in the terrain debug view's colours, shaded by the
//! terrain, one pixel per `--step` samples, north up. For checking the map against the real one
//! without launching the game.

use super::output::{answer, sha256};
use super::packs::guard_path;
use super::{Args, Outcome};
use crate::assets::cli::raster::rgb_png;
use crate::nodes::sim::core::SimCore;
use crate::simulation::biome::{BIOME_COUNT, BIOME_DEBUG_RGB, Biome};
use crate::simulation::core::config::WorldConfig;
use crate::simulation::vegetation::VegetationConfig;
use serde_json::json;
use std::path::Path;

/// Runs `biomes WORLD [--png FILE] [--step N]`.
pub(super) fn command(args: &Args) -> Outcome<(String, i32)> {
    args.known(&["--png", "--step", "--rows", "--where"])?;
    let world = Path::new(args.positional(1, "world definition (.sqlite)")?);
    guard_path(world)?;
    let step = match args.value("--step") {
        Some(n) => n
            .parse::<usize>()
            .ok()
            .filter(|&n| n > 0)
            .ok_or_else(|| format!("--step expects a whole number of samples, not '{n}'"))?,
        None => 1,
    };
    let text = world.to_str().ok_or("a world path must be UTF-8")?;
    let mut core = SimCore::new(WorldConfig::default());
    core.load_world_definition_internal(text, VegetationConfig::default())
        .map_err(|e| format!("{}: {e}", world.display()))?;
    let map = &core.biome_map;
    let (width, height) = map.grid_dimensions();
    let classes = map.clone_dense();
    let authored = core.authored_biomes.clone_dense();
    let mut resolved = [0usize; BIOME_COUNT];
    let mut from_data = [0usize; BIOME_COUNT];
    for (&class, &source) in classes.iter().zip(&authored) {
        resolved[usize::from(class)] += 1;
        if source == class {
            from_data[usize::from(class)] += 1;
        }
    }
    let total = classes.len().max(1);
    let rows: Vec<_> = Biome::ALL
        .iter()
        .map(|&biome| {
            let id = biome as usize;
            json!({"id": id, "biome": biome.name(), "samples": resolved[id],
                "share": resolved[id] as f64 / total as f64, "from_data": from_data[id]})
        })
        .collect();
    let mut summary = json!({"world": world.display().to_string(), "width": width, "height": height,
        "cell_m": map.cell_m(), "samples": classes.len(),
        "from_data": from_data.iter().sum::<usize>(), "classes_sha256": sha256(&classes)});
    if let Some(png) = args.value("--png") {
        guard_path(Path::new(png))?;
        let (image_w, image_h, pixels) = draw(&core, step);
        let bytes = rgb_png(image_w, image_h, &pixels)?;
        std::fs::write(png, bytes).map_err(|e| format!("{png}: {e}"))?;
        summary["png"] = json!({"path": png, "width": image_w, "height": image_h, "step": step});
    }
    Ok((
        answer(args, &rows, &summary, &["biome", "samples", "share"])?,
        0,
    ))
}

// Every `step`-th sample's class colour, lit by the terrain from the north-west. Row 0 is the
// world's north edge (-Z), as the map is read.
fn draw(core: &SimCore, step: usize) -> (usize, usize, Vec<u8>) {
    let map = &core.biome_map;
    let (width, height) = map.grid_dimensions();
    let cell = map.cell_m();
    let terrain = &core.heightmap;
    let (image_w, image_h) = (width.div_ceil(step), height.div_ceil(step));
    let mut pixels = Vec::with_capacity(image_w * image_h * 3);
    let light = {
        let (x, y, z) = (-0.5f32, 0.8f32, -0.3f32);
        let length = (x * x + y * y + z * z).sqrt();
        (x / length, y / length, z / length)
    };
    for row in 0..image_h {
        let z = row * step;
        for column in 0..image_w {
            let x = column * step;
            let rgb = BIOME_DEBUG_RGB[map.class_at_sample(x, z) as usize];
            let at = |x: usize, z: usize| terrain.get_height(x.min(width - 1), z.min(height - 1));
            let dx = (at(x + 1, z) - at(x.saturating_sub(1), z)) / (2.0 * cell);
            let dz = (at(x, z + 1) - at(x, z.saturating_sub(1))) / (2.0 * cell);
            let length = (dx * dx + 1.0 + dz * dz).sqrt();
            let shade = ((-dx * light.0 + light.1 - dz * light.2) / length).clamp(0.0, 1.0);
            let factor = 0.55 + 0.5 * shade;
            pixels.extend(
                rgb.iter()
                    .map(|&c| (f32::from(c) * factor).round().min(255.0) as u8),
            );
        }
    }
    (image_w, image_h, pixels)
}
