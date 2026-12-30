// SPDX-License-Identifier: GPL-3.0-or-later

//! Zoning for the page: the game's own hover and drag ([`ZoningDrag`]), answered at once, as one
//! thread allows. The parcels shown are those that the release cuts.

use super::super::core::SimCore;
use super::super::paint::{
    DragControl, Hover, PreviewAsk, ZoningDrag, ask_preview, preview_empty, preview_stamp, takes_over, words,
};
use super::super::render::paint_mask::rest::RestCut;
use super::super::render::paint_mask::{ChunkParcels, OutlineLook};
use crate::simulation::parcels::frontage::LineValue;
use crate::simulation::parcels::types::Point;
use serde_json::{Value, json};

/// The zoning under way, kept beside the city.
#[derive(Default)]
pub(super) struct Zoning {
    drag: ZoningDrag,
    // Of the parcels cut for a click at the pointer.
    hover: Option<u64>,
    // The parcels shown instead of the standing ones, by chunk, and their number: another cut
    // has another.
    chunks: Value,
    cut: u32,
}

/// Parcels and kerb lines as the page reads them: how many parcels, then each one's look
/// ([`OutlineLook::number`]), land use, number of corners and corners; then the kerb lines the
/// same way. Nothing for a chunk without any.
pub(super) fn plots(parcels: &ChunkParcels) -> Vec<u32> {
    if parcels.starts.is_empty() && parcels.curb_starts.is_empty() {
        return Vec::new();
    }
    let mut words = vec![parcels.starts.len() as u32];
    let mut lists = |starts: &[u32], points: &[[f64; 2]], looks: &[OutlineLook], uses: &[u8]| {
        for (at, &start) in starts.iter().enumerate() {
            let end = starts.get(at + 1).map_or(points.len(), |&end| end as usize);
            let points = &points[start as usize..end];
            let land_use = uses.get(at).copied().unwrap_or(0);
            words.extend([u32::from(looks[at].number()), u32::from(land_use), points.len() as u32]);
            words.extend(points.iter().flatten().map(|&m| (m as f32).to_bits()));
        }
    };
    lists(&parcels.starts, &parcels.points, &parcels.looks, &parcels.land_uses);
    lists(&parcels.curb_starts, &parcels.curb_points, &parcels.curb_looks, &[]);
    words
}

fn metres(points: &[Point]) -> Vec<[f64; 2]> {
    points.iter().map(|p| p.map(|mm| mm as f64 / 1000.0)).collect()
}

impl Zoning {
    /// Answers `question`: `["zone_values"]` names what can be zoned, `["zone_at" | "zone_press",
    /// block, value, x, z, cut]` says what a click there would do, or moves the drag that a press
    /// began, `["zone_release", x, z]` writes it, `["zone_stop"]` lets go. `cut` is the number of
    /// the parcels the page shows already: those it is not sent again.
    pub(super) fn answer(&mut self, core: &mut SimCore, question: &[Value]) -> Result<Value, String> {
        let number = |at: usize| question.get(at).and_then(Value::as_f64).unwrap_or(f64::NAN);
        let place = |at: usize| -> Result<Point, String> {
            let place = [number(at), number(at + 1)];
            if !place.iter().all(|m| m.abs() < 1e6) {
                return Err("no such place".to_owned());
            }
            Ok(place.map(|m| (m * 1000.0).round() as i64))
        };
        match question.first().and_then(Value::as_str).unwrap_or_default() {
            "zone_values" => Ok(values(core)),
            "zone_stop" => {
                self.let_go();
                Ok(Value::Null)
            }
            "zone_release" => {
                let done = self.drag.commit(core, place(1)?);
                let (said, parcels) = self.drag.said();
                let answer = json!({
                    "written": done.written, "click": done.click, "reason": done.reason,
                    "say": said, "parcels": parcels,
                });
                self.let_go();
                Ok(answer)
            }
            word @ ("zone_at" | "zone_press") => {
                let control = match question.get(1).and_then(Value::as_bool) {
                    Some(true) => DragControl::Block,
                    _ => DragControl::Street,
                };
                let value = LineValue::from_code(number(2) as u8).ok_or("no such land use")?;
                let at = place(3)?;
                if word == "zone_press" {
                    self.press(core, control, value, at);
                } else if !self.drag.is_active() && core.parcels.in_job() {
                    return Ok(Value::Null);
                }
                let mut answer = if self.drag.is_active() {
                    self.dragged(at)
                } else {
                    self.hovered(core, control, value, at)
                };
                answer["cut"] = self.cut.into();
                if number(5) != f64::from(self.cut) {
                    answer["chunks"] = self.chunks.clone();
                }
                Ok(answer)
            }
            name => Err(format!("no such question: {name}")),
        }
    }

    // The parcels shown instead go too, so what comes next has another number.
    fn let_go(&mut self) {
        *self = Self { cut: self.cut + u32::from(!self.chunks.is_null()), ..Self::default() };
    }

    fn press(&mut self, core: &mut SimCore, control: DragControl, value: LineValue, at: Point) {
        self.drag.cancel();
        let Some(press) = ZoningDrag::press(core, control, value, at) else {
            // The hover says why.
            return;
        };
        self.drag.begin(press);
        if !takes_over(self.hover.take(), self.drag.lines(), preview_stamp(&core.parcels)) {
            self.cut_drag();
        }
    }

    fn dragged(&mut self, at: Point) -> Value {
        if self.drag.move_to(at) {
            self.cut_drag();
        }
        let look = if self.drag.long_enough() { OutlineLook::Stretch } else { OutlineLook::StretchShort };
        let marks = self.drag.marks();
        let lines: Vec<_> = (self.drag.lines().iter().map(|(_, line)| (look.number(), metres(line))))
            .chain(marks.iter().map(|mark| (OutlineLook::Snap.number(), metres(mark))))
            .collect();
        json!({ "drag": true, "good": self.drag.long_enough(), "say": self.drag.status(), "lines": lines })
    }

    fn hovered(&mut self, core: &SimCore, control: DragControl, value: LineValue, at: Point) -> Value {
        let hover = Hover::at(&core.parcels, control, value, at);
        match ask_preview(&hover, value, &core.parcels, self.hover) {
            PreviewAsk::Keep => {}
            PreviewAsk::End => {
                self.hover = None;
                self.show(None);
            }
            PreviewAsk::Cut { key, lines, copy } => {
                self.show(Some((*copy).index().cut_hover(&lines)));
                self.hover = Some(key);
            }
        }
        let lines: Vec<_> = hover.lines().iter().map(|(line, look)| (look.number(), metres(line))).collect();
        json!({ "drag": false, "good": hover.found(), "say": hover.status(core, control), "lines": lines })
    }

    // Cuts the parcels that the release would leave.
    fn cut_drag(&mut self) {
        let cut = (self.drag.plan()).filter(|_| !self.drag.lines().is_empty()).map(|plan| plan.cut(self.drag.lines()));
        let empty = cut.as_ref()
            .and_then(|cut| preview_empty(self.drag.lines(), &self.drag.stretch_blocks(), cut));
        self.drag.landed(empty);
        self.show(cut);
    }

    fn show(&mut self, cut: Option<RestCut>) {
        let chunks = cut.map_or(Value::Null, |cut| {
            cut.chunks.iter().map(|chunk| json!([chunk.chunk[0], chunk.chunk[1], plots(&chunk.parcels)])).collect()
        });
        if chunks != self.chunks {
            self.chunks = chunks;
            self.cut += 1;
        }
    }
}

// What the tool gives, in the order of the game's tiles.
fn values(core: &SimCore) -> Value {
    (words::TOOL_VALUES.iter())
        .map(|&value| {
            let stocked = value.land_use().is_none_or(|land_use| words::land_use_stocked(core, land_use));
            json!({ "value": value.code(), "name": words::value_name(core, value), "stocked": stocked })
        })
        .collect()
}
