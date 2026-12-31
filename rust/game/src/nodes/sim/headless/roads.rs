// SPDX-License-Identifier: GPL-3.0-or-later

//! Drawing roads for the page: the game's own road tool ([`RoadToolSession`]), fed the page's
//! pointer and answered by the core at once, as one thread allows. What it shows is the game's
//! preview, and a click builds exactly that.

use super::super::benchmark::road_edit::RoadEditMetrics;
use super::super::core::{
    BATCH_TOO_LARGE_REASON, BatchVerdict, RoadCommitRequest, RoadPreviewContext, RoadPreviewRequest,
    RoadToolPublication, RoadToolShared, SimCore, polyline_length_m,
};
use super::super::road_tool::batch::{draft_requests, section_half_width_m};
use super::super::road_tool::frame::{DraftRefusal, GizmoLineClass, Phase, StrokeRequest};
use super::super::road_tool::height::ground_marks::push_height_labels;
use super::super::road_tool::height::{DraftSection, DraftStroke, draft_batch};
use super::super::road_tool::intent::type_spec;
use super::super::road_tool::labels::{LabelKind, LabelTone, ToolLabel};
use super::super::road_tool::measure::RoadTypeSpec;
use super::super::road_tool::modes::DrawMode;
use super::super::road_tool::outcome::PreviewOutcome;
use super::super::road_tool::session::{
    Pointer, PointerButton, RoadToolAction, RoadToolEvent, RoadToolOption, RoadToolSession,
};
use super::super::road_tool::wording::{NoticeFacts, ReasonFacts, label_text};
use crate::simulation::network::road_edit::{PreparedRoadInput, RoadProfile};
use crate::simulation::network::road_types::cost;
use crate::simulation::network::road_types::RoadType;
use godot::builtin::Vector3;
use metrum_rise_sim::clock::Instant;
use serde_json::{Value, json};
use std::sync::Arc;

mod change;
mod junction;
mod marks;
mod own;
mod turns;

/// The road being drawn, kept beside the city.
#[derive(Default)]
pub(super) struct Roads {
    session: Option<RoadToolSession>,
    // The city as the preview sees it; `None` until it is first caught up with.
    shared: Option<RoadToolShared>,
    standing: Option<Standing>,
    // The player's own road types.
    own: Vec<RoadType>,
}

// The last stroke previewed, on which city and land, and what came of it.
struct Standing {
    stroke: StrokeRequest,
    city: (u64, u64),
    outcome: PreviewOutcome,
    // The outlines of the lots it takes.
    lots: Lots,
}

fn flat(points: &[Vector3]) -> Vec<[f32; 2]> {
    points.iter().map(|p| [p.x, p.z]).collect()
}

// With heights, for what need not lie on the ground.
fn high(points: &[Vector3]) -> Vec<[f32; 3]> {
    points.iter().map(|p| [p.x, p.z, p.y]).collect()
}

// How long a road along `prepared` is, and what it costs.
fn price(prepared: &PreparedRoadInput, spec: RoadTypeSpec) -> (f64, f64) {
    let lanes = (spec.fwd_lanes, spec.bkw_lanes);
    let weight =
        cost::stroke_weight(lanes, prepared.median, prepared.parking, prepared.attributes, prepared.class);
    let long = polyline_length_m(&prepared.points);
    (long, long * cost::build_per_m(weight))
}

const fn section(spec: RoadTypeSpec, snap: bool) -> DraftSection {
    DraftSection {
        fwd_lanes: spec.fwd_lanes as i32,
        bkw_lanes: spec.bkw_lanes as i32,
        snap_to_existing_roads: snap,
        median: spec.median,
        parking: spec.parking,
        attributes: spec.attributes,
    }
}

type Lots = Vec<Vec<[f64; 2]>>;

// A road with heights of its own is several: on the ground, bridges and tunnels. Each is tried
// on what the ones before it leave, and joins them by snapping, so those always snap.
fn preview_parts(
    core: &SimCore,
    context: &mut RoadPreviewContext,
    parts: &[DraftStroke],
    stroke: &StrokeRequest,
) -> (PreviewOutcome, Lots) {
    let spec = stroke.spec;
    let requests =
        draft_requests(parts, section(spec, true), context.view.surface_generation);
    let Some(hover) = context.view.validate_batch(&requests) else {
        return (PreviewOutcome { reason: BATCH_TOO_LARGE_REASON.into(), ..Default::default() }, Lots::new());
    };
    let mut outcome = PreviewOutcome { valid: true, ..Default::default() };
    for (prepared, validation) in &hover {
        let (long, cost) = price(prepared, spec);
        outcome.length_m += long;
        outcome.build_cost += cost;
        if outcome.valid && !validation.is_valid {
            outcome.valid = false;
            outcome.reason = validation.invalid_reason.into();
            outcome.validation = Some(validation.clone());
        }
    }
    if !outcome.valid {
        context.clear_batch();
        return (outcome, Lots::new());
    }
    while context.preview_batch_step(&requests).0.verdict.is_none() {}
    let mut lots = Lots::new();
    if let Some(batch) = context.batch() {
        if let Some(BatchVerdict::Refused { reason, .. }) = &batch.verdict {
            outcome.valid = false;
            outcome.reason = reason.clone().into();
        }
        for part in &batch.strokes {
            outcome.demolish_count += part.take.buildings.len() as i64;
            lots.extend(super::orders::outlines(core, &part.take.built));
        }
    }
    (outcome, lots)
}

/// How near its last point a pointer rests on it, metres.
const RESTING_M: f32 = 3.0;

fn refusal_key(refusal: DraftRefusal) -> &'static str {
    match refusal {
        DraftRefusal::TooShort => "too_short",
        DraftRefusal::FoldBack => "fold_back",
        DraftRefusal::FullTurn => "full_turn",
        DraftRefusal::NoBiarc => "no_biarc",
        DraftRefusal::TightCurve => "road_tight_curve",
        DraftRefusal::TooLong => "batch_too_large",
    }
}

// The game's words for one chip.
fn words(kind: LabelKind, value: f64, tone: LabelTone, notice: &NoticeFacts) -> String {
    let mut out = String::new();
    label_text(&ToolLabel { kind, value, anchor: Vector3::ZERO, side: Default::default(), tone }, notice, &mut out);
    out
}

impl Roads {
    /// Takes the city an edit left, so that the next preview need not copy all of it.
    pub(super) fn follow(&mut self, publication: Option<RoadToolPublication>) {
        if let (Some(shared), Some(publication)) = (&self.shared, publication) {
            shared.publish(publication);
        }
    }

    /// Answers `question`: `["road_draw", type, mode, snap, guides, angle, length, onward,
    /// grade]` says how roads are drawn, `["road_at" | "road_press" | "road_release" | "road_click" |
    /// "road_build" | "road_raise" | "road_lower", ox, oy, oz, dx, dy, dz, shift, ctrl]` moves the
    /// pointer to a ray and there places a point or takes hold of one, lets go of it, does both,
    /// finishes or changes the height of the end, `["road_stop"]` lets go. The answer is what is drawn then.
    pub(super) fn answer(&mut self, core: &mut SimCore, question: &[Value]) -> Result<Value, String> {
        let word = question.first().and_then(Value::as_str).unwrap_or_default();
        if matches!(word, "road_check" | "road_own") {
            return Ok(self.own(question));
        }
        self.catch_up(core)?;
        let types = if word == "road_draw" { self.types() } else { Vec::new() };
        let shared = self.shared.as_ref().ok_or("no roads yet")?;
        let session = self.session.get_or_insert_with(RoadToolSession::new);
        let number = |at: usize| question.get(at).and_then(Value::as_f64).unwrap_or(0.0);
        let on = |at: usize| question.get(at).and_then(Value::as_bool).unwrap_or(false);
        {
            let view = shared.view.read().map_err(|e| e.to_string())?;
            match word {
                "road_draw" => {
                    let id = question.get(1).and_then(Value::as_str).unwrap_or_default();
                    let kind = types.iter().find(|kind| kind.id == id).ok_or("road_type_unknown")?;
                    let (mode, action) = match question.get(2).and_then(Value::as_str) {
                        Some("curve") => (DrawMode::SimpleCurve, RoadToolAction::ModeSimpleCurve),
                        Some("spline") => (DrawMode::ComplexCurve, RoadToolAction::ModeComplexCurve),
                        Some("freeform") => (DrawMode::Freeform, RoadToolAction::ModeFreeform),
                        _ => (DrawMode::Straight, RoadToolAction::ModeStraight),
                    };
                    if session.mode() != mode {
                        session.handle_event(&view, RoadToolEvent::Action(action));
                    }
                    let step = |at: usize| Some(number(at)).filter(|&step| step > 0.0);
                    for option in [
                        RoadToolOption::RoadType(type_spec(kind)?),
                        RoadToolOption::NetworkSnap(on(3)),
                        RoadToolOption::GuideLines(on(4)),
                        RoadToolOption::AngleStepDeg(step(5)),
                        RoadToolOption::LengthStepM(step(6)),
                        RoadToolOption::Continuous(on(7)),
                        RoadToolOption::StraightGrade(on(8)),
                    ] {
                        session.set_option(option);
                    }
                }
                "road_stop" => session.handle_event(&view, RoadToolEvent::Action(RoadToolAction::Cancel)),
                _ => {
                    let at = |from: usize| Vector3::from_array([0, 1, 2].map(|axis| number(from + axis) as f32));
                    let pointer = Pointer::Ray { origin: at(1), dir: at(4) };
                    session.handle_event(&view, RoadToolEvent::Pointer { pointer, shift: on(7), ctrl: on(8) });
                    match word {
                        "road_at" => {}
                        "road_click" => {
                            session.handle_event(&view, RoadToolEvent::Press(PointerButton::Left));
                            session.handle_event(&view, RoadToolEvent::Release(PointerButton::Left));
                        }
                        "road_press" => session.handle_event(&view, RoadToolEvent::Press(PointerButton::Left)),
                        "road_release" => session.handle_event(&view, RoadToolEvent::Release(PointerButton::Left)),
                        "road_build" => session.handle_event(&view, RoadToolEvent::Action(RoadToolAction::Confirm)),
                        "road_raise" => session.handle_event(&view, RoadToolEvent::Action(RoadToolAction::RaiseHandle)),
                        "road_lower" => session.handle_event(&view, RoadToolEvent::Action(RoadToolAction::LowerHandle)),
                        name => return Err(format!("no such question: {name}")),
                    }
                }
            }
        }
        let sent = session.take_commit();
        let built = sent.is_some_and(|stroke| self.build(core, stroke));
        self.catch_up(core)?;
        let stroke = self.session.as_ref().map(|session| session.frame().stroke.clone());
        if let Some(stroke) = stroke.filter(|stroke| stroke.points.len() > 1) {
            self.preview(core, &stroke);
        }
        Ok(self.shown(built))
    }

    /// Brings the preview's city up to date with the core's. The first time takes a second in a
    /// big city, so [`super::City::load`] does it.
    pub(super) fn catch_up(&mut self, core: &mut SimCore) -> Result<(), String> {
        let generation = core.road_tool_surface_generation;
        match &self.shared {
            None => {
                let first = core.publish_road_tool_view().ok_or("the roads are not ready")?;
                let shared = RoadToolShared::from_publication(first);
                shared.context.lock().map_err(|e| e.to_string())?.drawn = false;
                self.shared = Some(shared);
            }
            Some(shared) => {
                let stale = shared.view.read().map_err(|e| e.to_string())?.surface_generation != generation;
                if stale && let Some(publication) = core.publish_road_tool_view() {
                    shared.publish(publication);
                }
            }
        }
        if let (Some(shared), Some(land)) = (&self.shared, core.refresh_road_tool_land()) {
            shared.publish_land(land);
        }
        Ok(())
    }

    // The parts of the road being drawn, or why it has none; none either where it follows the
    // ground.
    fn parts(&mut self) -> Result<Vec<DraftStroke>, &'static str> {
        let (Some(shared), Some(session)) = (&self.shared, &mut self.session) else { return Ok(Vec::new()) };
        let Ok(view) = shared.view.read() else { return Ok(Vec::new()) };
        session.update_draft(&view);
        let draft = &session.frame().draft;
        draft.refusal.map_or_else(|| Ok(draft.strokes.clone()), Err)
    }

    // Previews `stroke`, unless that is what was previewed last.
    fn preview(&mut self, core: &SimCore, stroke: &StrokeRequest) {
        let parts = self.parts();
        let Some(shared) = &self.shared else { return };
        let Ok(mut context) = shared.context.lock() else { return };
        let land = shared.land();
        let city = (context.view.surface_generation, land.sequence());
        if self.standing.as_ref().is_some_and(|last| last.city == city && last.stroke == *stroke) {
            return;
        }
        let spec = stroke.spec;
        context.land = land;
        if stroke.grade.is_some() {
            context.last_preview = None;
            let (outcome, lots) = match parts {
                Ok(parts) => preview_parts(core, &mut context, &parts, stroke),
                Err(why) => (PreviewOutcome { reason: why.into(), ..Default::default() }, Lots::new()),
            };
            drop(context);
            self.standing = Some(Standing { stroke: stroke.clone(), city, outcome, lots });
            return;
        }
        context.clear_batch();
        let request = RoadPreviewRequest {
            surface_generation: city.0,
            points: stroke.points.clone(),
            fwd_lanes: spec.fwd_lanes.into(),
            bkw_lanes: spec.bkw_lanes.into(),
            snap_to_existing_roads: stroke.snap_to_existing_roads,
            profile: RoadProfile::FollowGround,
            median: spec.median,
            parking: spec.parking,
            attributes: spec.attributes,
        };
        let preview = Arc::new(context.preview_road_with_hue(request, spec.pockets, None));
        let (length_m, build_cost) = price(preview.plan.prepared(), spec);
        let take = preview.pieces.as_ref().map(|pieces| &pieces.take);
        let outcome = PreviewOutcome {
            valid: preview.validation.is_valid,
            reason: preview.validation.invalid_reason.into(),
            build_cost,
            length_m,
            demolish_count: take.map_or(0, |take| take.buildings.len() as i64),
            validation: Some(preview.validation.clone()),
            ..Default::default()
        };
        let lots = take.map_or_else(Vec::new, |take| super::orders::outlines(core, &take.built));
        context.last_preview = Some(preview);
        drop(context);
        self.standing = Some(Standing { stroke: stroke.clone(), city, outcome, lots });
    }

    // Builds `stroke` if its preview allows it, and tells the session.
    fn build(&mut self, core: &mut SimCore, stroke: StrokeRequest) -> bool {
        self.preview(core, &stroke);
        let parts = self.parts().unwrap_or_default();
        let allowed = self.standing.as_ref().is_some_and(|standing| standing.outcome.valid);
        let mut built = false;
        if allowed && let Some(shared) = &self.shared {
            let spec = stroke.spec;
            let outcome = if stroke.grade.is_some() {
                let section = section(spec, true);
                let requests = draft_requests(&parts, section, core.road_tool_surface_generation);
                let mut batch = draft_batch(parts, section);
                batch.preview =
                    shared.context.lock().ok().and_then(|mut context| context.take_batch_products(&requests));
                core.commit_road_batch(batch, Instant::now(), RoadEditMetrics::default()).outcome
            } else {
            let preview = shared.context.lock().ok().and_then(|context| context.last_preview.clone());
            let request = RoadCommitRequest {
                points: stroke.points,
                fwd_lanes: spec.fwd_lanes.into(),
                bkw_lanes: spec.bkw_lanes.into(),
                snap_to_existing_roads: stroke.snap_to_existing_roads,
                profile: RoadProfile::FollowGround,
                median: spec.median,
                parking: spec.parking,
                attributes: spec.attributes,
                preview,
            };
                core.commit_road_with_pockets(request, spec.pockets, Instant::now(), RoadEditMetrics::default())
            };
            built = outcome.committed;
            if let Some(publication) = outcome.road_snapshot {
                shared.publish(publication);
            }
            if !built && let Some(standing) = &mut self.standing {
                standing.outcome.reject();
            }
        }
        if let (Some(shared), Some(session)) = (&self.shared, &mut self.session)
            && let Ok(view) = shared.view.read()
        {
            session.handle_event(&view, RoadToolEvent::CommitAck { committed: built });
        }
        built
    }

    // What is drawn now, with what its preview said if it has one.
    fn shown(&self, built: bool) -> Value {
        let Some(session) = &self.session else { return Value::Null };
        let frame = session.frame();
        let stroke = &frame.stroke;
        let standing = self.standing.as_ref().filter(|last| last.stroke == *stroke);
        // A pointer still resting on the point it placed has drawn nothing to refuse.
        let resting = |refusal: &DraftRefusal| {
            *refusal == DraftRefusal::TooShort
                && {
                    let at = |p: Vector3| (p.x, p.z);
                    let (cursor, last) = (at(frame.cursor.position), frame.gizmos.handles.last().map(|&last| at(last)));
                    last.is_none_or(|(x, z)| (x - cursor.0).hypot(z - cursor.1) < RESTING_M)
                }
        };
        let refusal = frame.state.refusal.filter(|refusal| !resting(refusal)).map(refusal_key).unwrap_or_default();
        let mut notice = NoticeFacts {
            refusal,
            draft: ReasonFacts {
                geometry_measured: Some(frame.hud.radius_m.unwrap_or(-1.0)),
                geometry_limit: frame.hud.illegal_radius_m,
                ..Default::default()
            },
            ..Default::default()
        };
        if let Some(Standing { outcome, .. }) = standing {
            notice.preview_reason = &outcome.reason;
            notice.preview = outcome.reason_facts();
            notice.steep = outcome.steep();
            notice.demolish_count = outcome.demolish_count;
        }
        let bad = !refusal.is_empty() || standing.is_some_and(|last| !last.outcome.valid);
        // The height of the end in hand, else of the other.
        let mut ends = Vec::new();
        push_height_labels(&frame.ground_marks, &stroke.points, &frame.draft.runs, &mut ends);
        let mut say: Vec<String> = Vec::new();
        if bad {
            say.push(words(LabelKind::Notice, 0.0, LabelTone::Refused, &notice));
        } else if let Some(Standing { outcome, .. }) = standing {
            say.push(words(LabelKind::TotalLength, outcome.length_m, LabelTone::Normal, &notice));
            if let (Some(_), Some(run)) = (stroke.grade, frame.draft.runs.first()) {
                say.push(words(LabelKind::Slope, run.slope_percent, LabelTone::Normal, &notice));
            }
            say.push(words(LabelKind::Cost, outcome.build_cost, LabelTone::Normal, &notice));
            if notice.steep.is_some() || notice.demolish_count > 0 {
                say.push(words(LabelKind::Notice, 0.0, LabelTone::Warning, &notice));
            }
        } else if let Some(label) = frame.labels.iter().find(|label| matches!(label.kind, LabelKind::Hint(_))) {
            say.push(words(label.kind, 0.0, label.tone, &notice));
        }
        if let Some(end) = ends.last() {
            say.push(words(end.kind, end.value, end.tone, &notice));
        }
        let gizmos = &frame.gizmos;
        let lines: Vec<Value> = (0..gizmos.line_starts.len())
            .filter_map(|line| {
                let to = gizmos.line_starts.get(line + 1).map_or(gizmos.line_points.len(), |&to| to as usize);
                let kind = match gizmos.line_classes[line] {
                    GizmoLineClass::Guide | GizmoLineClass::Angle => "guide",
                    GizmoLineClass::GuideNear => "near",
                    GizmoLineClass::CornerArc => "corner",
                    GizmoLineClass::Tangent => "leg",
                    _ => return None,
                };
                Some(json!([kind, flat(&gizmos.line_points[gizmos.line_starts[line] as usize..to])]))
            })
            .collect();
        let cursor = frame.cursor;
        json!({
            "built": built,
            "placed": match frame.state.phase { Phase::Placing { placed } => placed, _ => 0 },
            "editing": frame.state.phase == Phase::Editing,
            "cursor": cursor.valid.then_some([cursor.position.x, cursor.position.z]),
            "stroke": if stroke.grade.is_some() { json!(high(&stroke.points)) } else { json!(flat(&stroke.points)) },
            "ends": frame.ground_marks.iter().flatten().map(|mark| high(&[mark.foot(), mark.point])).collect::<Vec<_>>(),
            "half": section_half_width_m(&section(session.spec(), true)),
            "lines": lines,
            "dots": flat(&gizmos.handles),
            "bad": bad,
            "say": say.join("  "),
            "lots": standing.map_or(&[][..], |last| &last.lots),
        })
    }
}
