//! A mutual trim of two surfaces that already cross, where a side of one still stops short of the
//! line the other is cut along and leaves an open slot (main's #44302): a flat floor that meets a
//! round wall at its two sides and ends before it in the middle. With Extend on, that side is
//! extended past the line and the surface trimmed again.

use std::collections::BTreeMap;

use super::*;
use crate::distance::Members;
use crate::record::{after, counts};

/// The most lengths tried for one surface's sides.
const TRIES: usize = 5;

/// A surface of a mutual trim cut by the other without growing first, and what the other keeps.
pub(super) struct Crossed<'a> {
    /// The surface as given, `name`d in messages.
    pub(super) x: &'a Body,
    pub(super) name: &'static str,
    /// What the trim keeps of it, and of the other.
    pub(super) trimmed: Body,
    pub(super) cut: Body,
    /// The other as it is, and what `x` grows toward.
    pub(super) other: &'a Body,
    pub(super) target: Target<'a>,
    /// Trims `x`, grown, by the other.
    pub(super) trim: Recut<'a>,
    /// Cuts the other by `x` as grown; `None` where its cut doesn't change by that.
    pub(super) recut: Option<Recut<'a>>,
}

/// What came of [`Crossed::close_slots`].
pub(super) struct Closed {
    pub(super) trimmed: Body,
    pub(super) cut: Body,
    /// The side that was grown, or left short and why; `None` where no side leaves a slot.
    pub(super) told: Option<FurtherSide>,
    /// `x` as it was grown, before its trim.
    pub(super) grown: Option<Body>,
}

/// The sides of a surface that leave a slot ([`Crossed::slots`]).
struct Slots {
    /// The middles of the surface's own boundary edges to extend.
    at: Vec<Vec3>,
    /// The middle of the first short edge, for the note.
    first: Vec3,
    /// The farthest the trimmed surface is from the other's cut line.
    most: f64,
}

impl Crossed<'_> {
    /// The two trimmed again with `x` extended at every side that leaves a slot; as they are where
    /// none does, without `extend`, or with [`ShortSides::Nearest`]. Where the extension can't be
    /// built or still leaves the slot, they stay as they are too, and that is told.
    pub(super) fn close_slots(self, extend: bool, sides: ShortSides, unproved: &mut Vec<UnprovedSide>) -> Result<Closed> {
        let x = self.x;
        let name = self.name;
        if !extend || sides == ShortSides::Nearest || !on_one_surface(x) {
            return Ok(self.left(None));
        }
        let short = |at: Option<Vec3>, why: String| {
            Some(FurtherSide { surface: name, at, left_short: Some(why), nearest_let_go: false, there: OtherThere::Cut })
        };
        let found = match self.slots(&self.trimmed, &self.cut) {
            Ok(Some(found)) => found,
            Ok(None) => return Ok(self.left(None)),
            Err(e) if halted(&e) => return Err(e),
            Err(e) => {
                let told = short(None, format!("its other sides can't be measured against the other's cut lines: {}", said(&e)));
                return Ok(self.left(told));
            }
        };
        let touch = touch_of(self.other).max(touch_of(x));
        let longest = x.size().max(1e-6) * 10.0;
        let mut length = (found.most * 1.5).max(touch * 100.0).min(longest);
        let mut tried_tight = false;
        let mut why = "extended, it still doesn't reach the line the other is cut along there".to_owned();
        for _ in 0..TRIES {
            let grown = match crate::extend_surface(x, &found.at, &natural(ExtendLimit::Distance(length))) {
                Ok(grown) => grown,
                Err(e) if halted(&e) => return Err(e),
                Err(e) => {
                    why = format!("it can't be continued to the other: {}", said(&e));
                    // A side that folds or wraps at that length may still reach the line.
                    if !tried_tight && length > found.most * 1.15 {
                        tried_tight = true;
                        length = (found.most * 1.1).max(touch * 100.0);
                        continue;
                    }
                    break;
                }
            };
            let mut of_x = Vec::new();
            let trimmed = match (self.trim)(&grown, &mut of_x) {
                Ok(t) => after(t, &grown, &counts(&[x])),
                Err(e) if halted(&e) => return Err(e),
                Err(e) => {
                    why = said(&e);
                    if length >= longest {
                        break;
                    }
                    length = (length * 2.0).min(longest);
                    continue;
                }
            };
            let mut of_other = Vec::new();
            let again = match self.recut {
                None => Ok(self.cut.clone()),
                Some(recut) => recut(&grown, &mut of_other),
            };
            match again.and_then(|cut| Ok((self.slots(&trimmed, &cut)?, cut))) {
                Ok((None, cut)) => {
                    let first = name == "first";
                    unproved.retain(|u| u.of_first != first && self.recut.is_none());
                    unproved.append(&mut of_x);
                    unproved.append(&mut of_other);
                    let told = FurtherSide { surface: name, at: Some(found.first), left_short: None, nearest_let_go: false, there: OtherThere::Cut };
                    return Ok(Closed { trimmed, cut, told: Some(told), grown: Some(grown) });
                }
                Ok((Some(still), _)) if length < longest => length = (length * 2.0).max(still.most * 1.5).min(longest),
                Ok((Some(_), _)) => break,
                Err(e) if halted(&e) => return Err(e),
                Err(e) => {
                    why = format!("grown there too, the result can't be cut again or checked: {}", said(&e));
                    break;
                }
            }
        }
        Ok(self.left(short(Some(found.first), why)))
    }

    /// The two as they were trimmed, with what is to be told of it.
    fn left(self, told: Option<FurtherSide>) -> Closed {
        Closed { trimmed: self.trimmed, cut: self.cut, told, grown: None }
    }

    /// The sides of `trimmed` that leave a slot against the line `cut` was cut along: a side whose
    /// two ends both lie on that line, which itself is off it, heads toward it and the other, and
    /// faces a stretch of it that `trimmed` doesn't cover. Both ends, so a side that is free at one
    /// end (a wall narrower than its floor, straight or slanted) is no such side. Each is carried
    /// back to the boundary edges of `x` it is a piece of.
    fn slots(&self, trimmed: &Body, cut: &Body) -> Result<Option<Slots>> {
        let (x, other) = (self.x, self.other);
        let touch = touch_of(other).max(touch_of(trimmed));
        let line = cut_edges_of(other, cut, touch)?;
        if line.is_empty() {
            return Ok(None);
        }
        let faces: Vec<usize> = (0..trimmed.face_count()).collect();
        let mut most = 0.0_f64;
        for (_, e) in edges_in_order(cut)?.into_iter().filter(|(k, _)| line.contains(k)) {
            let EdgeShape::Curve { curve, interval } = e.shape() else { continue };
            for i in 1..=9 {
                let p = v3(curve.point(interval.min() + (interval.max() - interval.min()) * f64::from(i) / 10.0));
                let d = distance_to(p, trimmed, Members::Faces(&faces))?;
                if d.is_finite() {
                    most = most.max(d);
                }
            }
        }
        if most <= touch {
            return Ok(None);
        }
        let to_line = |p: Vec3| distance_to(p, cut, Members::Edges(&line));
        let (rim, own) = (boundary(trimmed)?, boundary(x)?);
        let gap = self.target.gap(trimmed)?;
        let mut at: Vec<Vec3> = Vec::new();
        let mut first = None;
        for (k, ((mid, _), &edge)) in rim.edges.iter().zip(&rim.edge_ids).enumerate() {
            if gap.at(*mid)? <= touch || !ends_all(trimmed, &rim, k, |p| Ok(to_line(p)? <= touch))? || !heads_toward(trimmed, edge, *mid, &gap)? {
                continue;
            }
            // Toward the line itself too: the open side of a half round wall heads for the floor's
            // surface, but away from where the floor is cut.
            let Some(nearest) = crate::distance::point_closest(*mid, cut, Members::Edges(&line))? else { continue };
            if nearest.distance <= touch {
                continue;
            }
            let Some(inward) = inward_of(trimmed, edge)? else { continue };
            let step = (trimmed.size() * STEP).min(0.5 * nearest.distance);
            if to_line(*mid - inward * step)? >= nearest.distance - touch || distance_to(nearest.to, trimmed, Members::Faces(&faces))? <= touch {
                continue;
            }
            for mid in run_from(&rim, k) {
                for ((middle, _), &edge) in own.edges.iter().zip(&own.edge_ids) {
                    if distance_to(mid, x, Members::Edges(&[edge]))? <= touch {
                        first = first.or(Some(mid));
                        if !at.contains(middle) {
                            at.push(*middle);
                        }
                        break;
                    }
                }
            }
        }
        Ok(first.map(|first| Slots { at, first, most }))
    }
}

/// The free edges of `cut` that the cut of `other` made: their middles lie on `other`'s faces and
/// off its own boundary edges.
fn cut_edges_of(other: &Body, cut: &Body, touch: f64) -> Result<Vec<usize>> {
    let sides = boundary(other)?.ids;
    let inside: Vec<usize> = (0..other.face_count()).collect();
    let mut edges = Vec::new();
    for (k, e) in edges_in_order(cut)? {
        if e.uses().len() != 1 {
            continue;
        }
        let Some(mid) = edge_middle(e) else { continue };
        if distance_to(mid, other, Members::Faces(&inside))? <= touch
            && (sides.is_empty() || distance_to(mid, other, Members::Edges(&sides))? > touch)
        {
            edges.push(k);
        }
    }
    Ok(edges)
}

/// Whether the boundary side of `x` that holds edge `k` of `rim` ([`run_edges`]) has two ends, and
/// `is` holds of both.
fn ends_all(x: &Body, rim: &Boundary, k: usize, is: impl Fn(Vec3) -> Result<bool>) -> Result<bool> {
    let mut met: BTreeMap<VertexId, usize> = BTreeMap::new();
    for v in run_edges(rim, k).iter().filter_map(|k| rim.edges.get(*k)).flat_map(|(_, ends)| ends) {
        *met.entry(*v).or_default() += 1;
    }
    let ends: Vec<VertexId> = met.into_iter().filter(|(_, n)| *n == 1).map(|(v, _)| v).collect();
    if ends.len() != 2 {
        return Ok(false);
    }
    for v in ends {
        let Some(v) = x.scx()?.vertex(v) else { return Ok(false) };
        if !is(v3(v.point()))? {
            return Ok(false);
        }
    }
    Ok(true)
}

/// The direction from boundary edge `edge` of `x` into its face, at the edge's middle; `None` where
/// it has none.
fn inward_of(x: &Body, edge: usize) -> Result<Option<Vec3>> {
    let Some(&face) = x.topology().edge_faces(edge).first() else { return Ok(None) };
    match x.edge_inward(edge, face) {
        Ok(v) => Ok(Some(v.into())),
        Err(e) if halted(&e) => Err(e),
        Err(_) => Ok(None),
    }
}
