//! Derived guide routing on the native quilt, preserving original rim provenance.
use super::*;
use crate::forms::scx_read::{self, Rec, RecEdge};
use crate::forms::selection_guides::{DisplayGuide, DisplayGuidePoint, mesh_with_guides};
use crate::kernel::GuidedMesh;
use kernel::history::{BodyHistory, EdgeOrigin, History};
use solidcraft_kernel::curves::pcurve_eval;

fn unsupported(reason: &str) -> DocError {
    invalid(format!("not supported yet: co-sampled Surface quilt: {reason}"))
}

struct Atlas<'a> {
    rec: Rec<'a>,
    source_edges: Vec<Option<usize>>,
    surfaces: Vec<kernel::FaceGeometry>,
    domains: Vec<scx_read::Domain>,
    /// The quilt's resolution (mm): two places farther apart are never one.
    zone: f64,
}
/// A place on the fixed rim: the source's own edge and the parameter on it, and the quilt's
/// vertex there if it has one.
#[derive(Clone, Copy, Debug)]
struct RimStation {
    source: usize,
    parameter: f64,
    vertex: Option<u32>,
}
/// An end of one of the quilt's outer edges, and its fraction of the whole rim.
struct RimEnd {
    edge: usize,
    fraction: f64,
    at: RimStation,
}
#[derive(Clone, Copy)]
struct Node {
    face: usize,
    uv: [f64; 2],
    point: Vec3,
    anchor: Option<DisplayGuidePoint>,
}

#[cfg(test)]
pub(in crate::forms) fn display(
    patch: &kernel::Body,
    open: &kernel::Body,
    source: &kernel::Body,
    edges: &[[usize; 2]],
    rim: &QuiltRim,
    samples: &[Vec<Vec3>],
    tolerance: f64,
) -> Result<GuidedMesh> {
    display_routed(patch, open, source, edges, rim, samples, tolerance).map(|display| display.sampled)
}
pub(super) struct RoutedDisplay {
    pub sampled: GuidedMesh,
    pub exact: super::super::NativeGuides,
}
pub(super) fn display_routed(
    patch: &kernel::Body,
    open: &kernel::Body,
    source: &kernel::Body,
    edges: &[[usize; 2]],
    rim: &QuiltRim,
    samples: &[Vec<Vec3>],
    tolerance: f64,
) -> Result<RoutedDisplay> {
    let (pieces, groups) = route(patch, open, source, edges, rim, samples)?;
    let mut sampled = mesh_with_guides(patch, &kernel::MeshTolerance::chord(tolerance.min(0.05)), &pieces)?;
    let mut guides = Vec::with_capacity(groups.len());
    for group in &groups {
        let mut curve = Vec::new();
        for id in group {
            let piece = sampled.guides.get(*id).ok_or_else(|| unsupported("lost a routed guide piece"))?;
            let first = *piece.first().ok_or_else(|| unsupported("empty routed guide piece"))?;
            if let Some(&last) = curve.last() {
                if last != first {
                    return Err(unsupported("adjacent charts did not retain one canonical station"));
                }
                curve.extend(piece.iter().skip(1).copied());
            } else {
                curve.extend(piece.iter().copied());
            }
        }
        guides.push(curve);
    }
    sampled.guides = guides;
    let routes = edges
        .iter()
        .zip(groups)
        .map(|(&edge, group)| {
            let pieces = group
                .into_iter()
                .map(|id| pieces.get(id).cloned().ok_or_else(|| unsupported("lost exact routed guide piece")))
                .collect::<Result<_>>()?;
            Ok(super::super::NativeGuide { edge, pieces })
        })
        .collect::<Result<_>>()?;
    Ok(RoutedDisplay { sampled, exact: super::super::NativeGuides { body: patch.clone(), edges: routes } })
}

fn route(
    patch: &kernel::Body,
    open: &kernel::Body,
    source: &kernel::Body,
    edges: &[[usize; 2]],
    rim: &QuiltRim,
    samples: &[Vec<Vec3>],
) -> Result<(Vec<DisplayGuide>, Vec<Vec<usize>>)> {
    if edges.len() != samples.len() || patch.face_count() > 64 || edges.len() > 544 {
        return Err(unsupported("guide/chart budget exhausted"));
    }
    let surfaces = (0..patch.face_count()).map(|face| kernel::face_geometry(patch, face)).collect::<kernel::Result<Vec<_>>>()?;
    let domains: Vec<_> = surfaces.iter().map(|face| scx_read::domain(&face.surface)).collect();
    if domains.iter().any(|domain| domain.range.iter().any(Option::is_none) || domain.period.iter().any(Option::is_some)) {
        return Err(unsupported("requires bounded nonperiodic native charts"));
    }
    let patch_history = patch.history().ok_or_else(|| unsupported("missing patch rim history over the open source"))?;
    let open_history = open.history().ok_or_else(|| unsupported("missing open rim history over the original source"))?;
    let source_edges = rim_sources(patch, open, source, patch_history, open_history)?;
    let zone = patch.scx()?.resolution().zone().mm();
    let atlas = Atlas { rec: scx_read::rec(patch)?, source_edges, surfaces, domains, zone };
    let source = scx_read::rec(source)?;
    let mut pieces = Vec::new();
    let mut groups = Vec::with_capacity(edges.len());
    let mut trace_budget = 4096usize;
    for (&edge, samples) in edges.iter().zip(samples) {
        let mut group = Vec::new();
        if let Some((start, span)) = rim.arc(edge)? {
            atlas.perimeter(rim, edge, [start, span], &mut pieces, &mut group)?;
        } else {
            let mut nodes = Vec::with_capacity(samples.len());
            for (index, &point) in samples.iter().enumerate() {
                let control = if index == 0 {
                    Some(edge[0])
                } else if index + 1 == samples.len() {
                    Some(edge[1])
                } else {
                    None
                };
                let anchor = control.map(|control| atlas.fixed_station(&source, rim, control)).transpose()?.flatten();
                nodes.push(match anchor {
                    Some(anchor) => atlas.anchored(point, anchor)?,
                    None => atlas.identify(point)?,
                });
            }
            for pair in nodes.windows(2) {
                let (a, b) = (
                    *pair.first().ok_or_else(|| unsupported("missing guide station"))?,
                    *pair.get(1).ok_or_else(|| unsupported("missing next guide station"))?,
                );
                atlas.trace(a, b, 0, &mut trace_budget, &mut pieces, &mut group)?;
            }
        }
        groups.push(group);
    }
    Ok((pieces, groups))
}

/// Identity comes only from the two operations' checked edge origins. A native
/// record round trip may round a homogeneous coefficient; it must still retain
/// the source's own parameter basis and bounded interval through both steps.
pub(in crate::forms) fn rim_sources(
    patch: &kernel::Body,
    open: &kernel::Body,
    source: &kernel::Body,
    patch_history: &History,
    open_history: &History,
) -> Result<Vec<Option<usize>>> {
    patch_history.check(patch, &[open])?;
    open_history.check(open, &[source])?;
    let origin = |history: &History, id: usize| -> Result<usize> {
        let entry = history.edges.get(id).ok_or_else(|| unsupported("missing native rim edge origin"))?;
        let [EdgeOrigin::Edge { operand: 0, edge }] = entry.origins.as_slice() else {
            return Err(unsupported("native rim requires one original operand edge"));
        };
        Ok(*edge)
    };
    let (patch, open, source) = (scx_read::rec(patch)?, scx_read::rec(open)?, scx_read::rec(source)?);
    patch
        .edges
        .iter()
        .enumerate()
        .map(|(id, edge)| {
            if edge.uses.len() != 1 {
                return Ok(None);
            }
            let open_id = origin(patch_history, id)?;
            let source_id = origin(open_history, open_id)?;
            let middle = open.edges.get(open_id).ok_or_else(|| unsupported("missing open rim edge"))?;
            let original = source.edges.get(source_id).ok_or_else(|| unsupported("missing original rim edge"))?;
            if !retained_parameters(original, middle) || !retained_parameters(middle, edge) {
                return Err(unsupported("native rim history changed its original intrinsic parameterization"));
            }
            Ok(Some(source_id))
        })
        .collect()
}

/// This certifies a parameter correspondence AFTER history chose the edge; it
/// never associates nearby curves. Identical positive weights and knots retain
/// the same oriented rational basis. Only xyz coefficient roundoff from native
/// homogeneous -> Euclidean -> homogeneous record conversion is accepted.
/// A division and multiplication convert each coefficient; the fixed relative
/// eight-epsilon bound covers small native record conversions, independently
/// of fitting tolerance. It never chooses the edge's identity.
pub(in crate::forms) fn retained_parameters(original: &RecEdge<'_>, edge: &RecEdge<'_>) -> bool {
    if !original.interval.iter().chain(&edge.interval).all(|value| value.is_finite())
        || original.interval[0] >= original.interval[1]
        || edge.interval[0] >= edge.interval[1]
        || edge.interval[0] < original.interval[0]
        || edge.interval[1] > original.interval[1]
    {
        return false;
    }
    let (Some(a), Some(b)) = (original.curve, edge.curve) else { return false };
    if a == b {
        return true;
    }
    let (scx_curve::Curve::Nurbs(a), scx_curve::Curve::Nurbs(b)) = (a, b) else { return false };
    let (Some(a_points), Some(a_weights), Some(b_points), Some(b_weights)) = (a.weighted_points(), a.weights(), b.weighted_points(), b.weights())
    else {
        return false;
    };
    a.knots() == b.knots()
        && a.knots().iter().all(|value| value.is_finite())
        && a_points.len() >= 2
        && a_points.len() == b_points.len()
        && a_weights.len() == a_points.len()
        && b_weights.len() == b_points.len()
        && a_points.iter().zip(a_weights).zip(b_points.iter().zip(b_weights)).all(|((a, &aw), (b, &bw))| {
            aw.is_finite()
                && aw > 0.0
                && aw == bw
                && a.iter().zip(b).all(|(&a, &b)| a.is_finite() && b.is_finite() && (a - b).abs() <= 8.0 * f64::EPSILON * a.abs().max(b.abs()))
        })
}

fn push(pieces: &mut Vec<DisplayGuide>, group: &mut Vec<usize>, face: usize, points: Vec<DisplayGuidePoint>) -> Result<()> {
    if points.windows(2).all(|pair| pair[0] == pair[1]) {
        return Ok(());
    }
    if let Some(&id) = group.last()
        && let Some(piece) = pieces.get_mut(id)
        && piece.face as usize == face
        && piece.points.last() == points.first()
    {
        piece.points.extend(points.into_iter().skip(1));
        return Ok(());
    }
    if pieces.len() >= 20_000 {
        return Err(unsupported("routed piece budget exhausted"));
    }
    group.push(pieces.len());
    pieces.push(DisplayGuide { face: u32::try_from(face).map_err(|_| unsupported("face index overflow"))?, points });
    Ok(())
}

impl Atlas<'_> {
    /// Subdivide a derived display path when one sample interval crosses more
    /// than one chart sector. Identity at joins always comes from native edges
    /// or a certified shared native vertex, never from a nearby trim guess.
    fn trace(&self, a: Node, b: Node, depth: u8, budget: &mut usize, pieces: &mut Vec<DisplayGuide>, group: &mut Vec<usize>) -> Result<()> {
        if a.face == b.face {
            return push(pieces, group, a.face, vec![self.station(a)?, self.station(b)?]);
        }
        let record = &self.rec;
        let adjacent = record
            .edges
            .iter()
            .filter(|edge| edge.uses.iter().any(|use_| use_.face as usize == a.face) && edge.uses.iter().any(|use_| use_.face as usize == b.face))
            .count();
        if adjacent == 1 {
            if let Ok((edge, parameter)) = self.transition(a, b) {
                let seam = DisplayGuidePoint::Edge { edge, parameter };
                push(pieces, group, a.face, vec![self.station(a)?, seam])?;
                return push(pieces, group, b.face, vec![seam, self.station(b)?]);
            }
        } else if adjacent == 0
            && let Some((left, right)) = self.vertex_transition(a, b)?
        {
            push(pieces, group, a.face, vec![self.station(a)?, left])?;
            return push(pieces, group, b.face, vec![right, self.station(b)?]);
        }
        if depth >= 16 {
            return Err(unsupported("chart tracing exceeded its bounded subdivision depth"));
        }
        *budget = budget.checked_sub(1).ok_or_else(|| unsupported("chart tracing exhausted its station budget"))?;
        let query = a.point * 0.5 + b.point * 0.5;
        let mut candidates = Vec::with_capacity(self.surfaces.len());
        for face in 0..self.surfaces.len() {
            let node = self.project(face, query, None)?;
            candidates.push((node.point.dist(query), node));
        }
        let &(distance, best) =
            candidates.iter().min_by(|a, b| a.0.total_cmp(&b.0)).ok_or_else(|| unsupported("no finite chart tracing projection"))?;
        for &(other_distance, other) in &candidates {
            let error =
                4.0 * self.rounding(best)?.max(self.rounding(other)?) + 64.0 * f64::EPSILON * (query.len() + best.point.len() + other.point.len());
            if (distance - other_distance).abs() <= error && best.point.dist(other.point) > error {
                return Err(unsupported("chart tracing has equally close distinct surface branches"));
            }
        }
        let middle = self.identify(best.point)?;
        if middle.point == a.point || middle.point == b.point {
            return Err(unsupported("chart tracing cannot make finite progress"));
        }
        self.trace(a, middle, depth + 1, budget, pieces, group)?;
        self.trace(middle, b, depth + 1, budget, pieces, group)
    }
    fn vertex_transition(&self, a: Node, b: Node) -> Result<Option<(DisplayGuidePoint, DisplayGuidePoint)>> {
        let record = &self.rec;
        let vertices = |face: usize| -> Result<std::collections::BTreeSet<u32>> {
            let face = record.faces.get(face).ok_or_else(|| unsupported("missing vertex transition face"))?;
            let mut out = std::collections::BTreeSet::new();
            for use_ in face.loops.iter().flatten() {
                let edge = record.edges.get(use_.edge as usize).ok_or_else(|| unsupported("missing vertex transition edge"))?;
                out.extend(edge.vertices);
            }
            Ok(out)
        };
        let (left, right) = (vertices(a.face)?, vertices(b.face)?);
        let common: Vec<_> = left.intersection(&right).copied().collect();
        let [vertex] = common.as_slice() else { return Ok(None) };
        let native = record.vertices.get(*vertex as usize).ok_or_else(|| unsupported("missing transition vertex"))?;
        let point = Vec3::new(native[0], native[1], native[2]);
        let (left, right, query) = self.transition_feet(a, b)?;
        let bound = 16.0 * f64::EPSILON.sqrt() * a.point.dist(b.point) + 4.0 * self.rounding(left)?.max(self.rounding(right)?);
        if left.point.dist(point) > bound || right.point.dist(point) > bound || left.point.dist(right.point) > bound {
            return Ok(None);
        }
        // Distant sectors can both clamp to their common centre while an
        // intervening chart is actually closer to this off-centre query. That
        // requires tracing those sectors, not a shortcut through the vertex.
        let vertex_distance = point.dist(query);
        for face in 0..self.surfaces.len() {
            let candidate = self.project(face, query, None)?;
            let distance = candidate.point.dist(query);
            if distance + bound < vertex_distance || distance <= vertex_distance + bound && candidate.point.dist(point) > bound {
                return Ok(None);
            }
        }
        Ok(Some((self.vertex_station(a.face, *vertex)?, self.vertex_station(b.face, *vertex)?)))
    }
    fn vertex_station(&self, face: usize, vertex: u32) -> Result<DisplayGuidePoint> {
        let record = &self.rec;
        let source = record.vertices.get(vertex as usize).ok_or_else(|| unsupported("missing canonical transition vertex"))?;
        let point = Vec3::new(source[0], source[1], source[2]);
        let face_record = record.faces.get(face).ok_or_else(|| unsupported("missing transition vertex face"))?;
        let mut candidates = Vec::new();
        for use_ in face_record.loops.iter().flatten() {
            let edge = record.edges.get(use_.edge as usize).ok_or_else(|| unsupported("missing incident transition edge"))?;
            for (endpoint, &id) in edge.vertices.iter().enumerate() {
                if id == vertex {
                    let parameter = edge.interval[endpoint];
                    let uv = use_.pcurve.and_then(|c| pcurve_eval(c, parameter)).ok_or_else(|| unsupported("transition vertex pcurve failed"))?;
                    candidates.push((uv, DisplayGuidePoint::Edge { edge: use_.edge, parameter }));
                }
            }
        }
        let &(uv, station) = candidates.first().ok_or_else(|| unsupported("transition vertex is not incident to its chart"))?;
        if candidates.iter().any(|&(other, _)| other != uv) {
            return Err(unsupported("transition vertex has ambiguous chart coordinates"));
        }
        let surface = self.surfaces.get(face).ok_or_else(|| unsupported("missing transition vertex chart"))?;
        let node = Node { face, uv, point: scx_read::surface_point(&surface.surface, uv[0], uv[1]), anchor: Some(station) };
        if node.point.dist(point) > self.rounding(node)? {
            return Err(unsupported("transition vertex pcurve disagrees with its canonical position"));
        }
        Ok(station)
    }
    fn transition_feet(&self, a: Node, b: Node) -> Result<(Node, Node, Vec3)> {
        let (mut low, mut high) = (0.0, 1.0);
        let (mut left, mut right) = (a, b);
        let mut query = a.point;
        for _ in 0..56 {
            let t = 0.5 * (low + high);
            query = a.point * (1.0 - t) + b.point * t;
            left = self.project(a.face, query, Some(left.uv))?;
            right = self.project(b.face, query, Some(right.uv))?;
            if left.point.dist(query) <= right.point.dist(query) {
                low = t;
            } else {
                high = t;
            }
        }
        Ok((left, right, query))
    }
    /// Every end of the quilt's outer edges, on the source's rim.
    fn rim_ends(&self, rim: &QuiltRim) -> Result<Vec<RimEnd>> {
        let mut ends = Vec::new();
        for (id, edge) in self.rec.edges.iter().enumerate().filter(|(_, edge)| edge.uses.len() == 1) {
            let source = self.source_edges.get(id).copied().flatten().ok_or_else(|| unsupported("missing outer edge's original source"))?;
            for (parameter, vertex) in edge.interval.into_iter().zip(edge.vertices) {
                let coordinate = rim
                    .support
                    .original_coordinate(source, parameter)
                    .map_err(|_| unsupported("outer quilt edge does not belong to its original support rim"))?;
                let at = RimStation { source, parameter, vertex: Some(vertex) };
                ends.push(RimEnd { edge: id, fraction: rim.support.fraction(&coordinate)?, at });
            }
        }
        Ok(ends)
    }
    /// The one place of a logical control on the rim, the same for every guide that ends there.
    /// It is a vertex of the quilt where the two are one place but for rounding: no farther
    /// apart along the edge between them than the roundings that placed the control (a
    /// fraction of the whole rim, then a parameter of this edge), nor than the quilt's
    /// resolution. A longer rim's fractions round by more than that; there the control and the
    /// vertex stay two places. Two vertices it could be are refused.
    fn control_station(&self, rim: &QuiltRim, ends: &[RimEnd], control: usize) -> Result<Option<RimStation>> {
        let Some(&fraction) = rim.coordinates.get(&control) else { return Ok(None) };
        let (source, parameter) = rim.support.original_parameter(&rim.support.coordinate(fraction)?)?;
        let on_source = || ends.iter().filter(|end| end.at.source == source);
        if let Some(end) = on_source().find(|end| end.at.parameter == parameter) {
            return Ok(Some(end.at));
        }
        let mut station = RimStation { source, parameter, vertex: None };
        for end in on_source() {
            let curve = self.rec.edges.get(end.edge).and_then(|edge| edge.curve).ok_or_else(|| unsupported("missing native rim curve"))?;
            let (low, high) = (parameter.min(end.at.parameter), parameter.max(end.at.parameter));
            // The fastest the curve goes between the two, or a little more.
            let [d] = curve.enclose_jet_over(low, high).d;
            let speed: f64 = [d.x, d.y, d.z].into_iter().map(scx_num::interval::Ivl::mag).sum();
            let rounding = 8.0 * f64::EPSILON * (rim.support.length() + speed * low.abs().max(high.abs()));
            let apart = speed * (high - low);
            if !apart.is_finite() || apart > rounding.min(self.zone) {
                continue;
            }
            if station.vertex.is_some_and(|vertex| end.at.vertex != Some(vertex)) {
                return Err(unsupported("a fixed control is a rounding from two native rim vertices"));
            }
            station = end.at;
        }
        Ok(Some(station))
    }
    /// All incident guides reuse the immutable logical control's ORIGINAL rim
    /// parameter. Projecting its world position back through a chart would lose
    /// this identity by a rounding step and create conflicting fixed UV nodes.
    fn fixed_station(&self, source: &Rec<'_>, rim: &QuiltRim, control: usize) -> Result<Option<DisplayGuidePoint>> {
        let Some(station) = self.control_station(rim, &self.rim_ends(rim)?, control)? else { return Ok(None) };
        let (source_id, parameter) = (station.source, station.parameter);
        let original = source.edges.get(source_id).ok_or_else(|| unsupported("missing fixed control source curve"))?;
        let record = &self.rec;
        let mut candidates = Vec::new();
        for (id, edge) in record
            .edges
            .iter()
            .enumerate()
            .filter(|(id, edge)| edge.uses.len() == 1 && self.source_edges.get(*id).copied().flatten() == Some(source_id))
        {
            if let Some(parameter) = rim_parameter(original, parameter, edge.interval) {
                candidates.push((id, parameter));
            }
        }
        let &(first, parameter) = candidates.first().ok_or_else(|| unsupported("fixed control has no original native rim interval"))?;
        if candidates.len() > 1 {
            let vertex = |id: usize, t| -> Option<u32> { record.edges.get(id)?.vertex_at(t) };
            let first_vertex = vertex(first, parameter).ok_or_else(|| unsupported("fixed control has ambiguous native rim intervals"))?;
            if candidates.iter().any(|&(id, t)| vertex(id, t) != Some(first_vertex)) {
                return Err(unsupported("fixed control intervals do not share its original native vertex"));
            }
        }
        Ok(Some(DisplayGuidePoint::Edge { edge: u32::try_from(first).map_err(|_| unsupported("edge index overflow"))?, parameter }))
    }
    fn anchored(&self, point: Vec3, anchor: DisplayGuidePoint) -> Result<Node> {
        let DisplayGuidePoint::Edge { edge, parameter } = anchor else {
            return Err(unsupported("fixed control anchor requires a native edge"));
        };
        let native = self.rec.edges.get(edge as usize).ok_or_else(|| unsupported("missing anchored edge"))?;
        let [use_] = native.uses.as_slice() else { return Err(unsupported("fixed rim anchor requires one outer face")) };
        let face = use_.face as usize;
        let record = self.rec.faces.get(face).ok_or_else(|| unsupported("missing anchored face"))?;
        let mut uses = record.loops.iter().flatten().filter(|use_| use_.edge == edge);
        let use_ = uses.next().ok_or_else(|| unsupported("missing anchored pcurve"))?;
        if uses.next().is_some() {
            return Err(unsupported("ambiguous anchored pcurve"));
        }
        let uv = use_.pcurve.and_then(|c| pcurve_eval(c, parameter)).ok_or_else(|| unsupported("anchored pcurve failed"))?;
        let surface = self.surfaces.get(face).ok_or_else(|| unsupported("missing anchored chart"))?;
        let on = scx_read::surface_point(&surface.surface, uv[0], uv[1]);
        let mut node = Node { face, uv, point: on, anchor: Some(anchor) };
        if !point.is_finite() || point.dist(on) > self.rounding(node)? {
            return Err(unsupported("fixed logical control disagrees with its original native rim station"));
        }
        node.point = point;
        Ok(node)
    }
    /// The parameter on native edge `id` of a place on it, `None` for a place elsewhere. A
    /// closed edge has its vertex at both ends: `low` picks the lower one.
    fn on_native(&self, id: usize, at: RimStation, low: bool) -> Option<f64> {
        let edge = self.rec.edges.get(id)?;
        let [a, b] = edge.interval;
        let Some(vertex) = at.vertex else {
            let inside = self.source_edges.get(id).copied().flatten() == Some(at.source) && at.parameter > a && at.parameter < b;
            return inside.then_some(at.parameter);
        };
        match edge.vertices.map(|v| v == vertex) {
            [true, true] => Some(if low { a } else { b }),
            [true, false] => Some(a),
            [false, true] => Some(b),
            [false, false] => None,
        }
    }
    fn perimeter(
        &self,
        rim: &QuiltRim,
        logical: [usize; 2],
        [start, span]: [f64; 2],
        pieces: &mut Vec<DisplayGuide>,
        group: &mut Vec<usize>,
    ) -> Result<()> {
        let ends = self.rim_ends(rim)?;
        let control = |id| self.control_station(rim, &ends, id)?.ok_or_else(|| unsupported("missing original rim control"));
        let (first, last) = (control(logical[0])?, control(logical[1])?);
        // Every native vertex between the two controls is a station, however short the piece it
        // ends. Only a control's own vertex is left out, as the control is that station.
        let mut stations = vec![(0.0, first), (1.0, last)];
        for end in &ends {
            if stations.iter().any(|(_, station)| station.vertex == end.at.vertex) {
                continue;
            }
            let distance = if span > 0.0 { (end.fraction - start).rem_euclid(1.0) } else { -(start - end.fraction).rem_euclid(1.0) };
            let t = distance / span;
            if t > 0.0 && t < 1.0 {
                stations.push((t, end.at));
            }
        }
        // The rest only sample the rim (a corner among them is a native vertex already): one a
        // rounding from a station above adds nothing.
        let same = 8.0 * f64::EPSILON / span.abs();
        let fixed = stations.len();
        for t in rim.stations(logical)? {
            if stations.iter().take(fixed).any(|(other, _)| (t - other).abs() <= same) {
                continue;
            }
            let (source, parameter) = rim.support.original_parameter(&rim.support.coordinate((start + t * span).rem_euclid(1.0))?)?;
            stations.push((t, RimStation { source, parameter, vertex: None }));
        }
        if stations.len() > 4096 {
            return Err(unsupported("fixed rim station budget exhausted"));
        }
        stations.sort_by(|a, b| a.0.total_cmp(&b.0));
        for pair in stations.windows(2) {
            let &[(low, from), (high, to)] = pair else { continue };
            if from.vertex.is_none() && to.vertex.is_none() && from.source == to.source && from.parameter == to.parameter {
                continue;
            }
            // The one native edge that leads from this place to the next the way the rim runs.
            let mut found = None;
            for [start_end, stop_end] in ends.as_chunks::<2>().0 {
                let source = start_end.at.source;
                let along = rim.support.original_coordinate(source, start_end.at.parameter)?.fraction
                    < rim.support.original_coordinate(source, stop_end.at.parameter)?.fraction;
                let rising = along == (span > 0.0);
                let id = start_end.edge;
                let (Some(a), Some(b)) = (self.on_native(id, from, rising), self.on_native(id, to, !rising)) else { continue };
                if a == b || (a < b) != rising {
                    continue;
                }
                if found.replace((id, a, b)).is_some() {
                    return Err(unsupported("rim segment has more than one native interval"));
                }
            }
            let (id, a, b) = found.ok_or_else(|| {
                unsupported(&format!(
                    "rim segment is on no one native interval: logical={logical:?}, arc=[{start:.17e},{span:.17e}], segment=[{low:.17e},{high:.17e}], from={from:?}, to={to:?}"
                ))
            })?;
            let use_ = self.rec.edges.get(id).and_then(|edge| edge.uses.first()).ok_or_else(|| unsupported("missing outer edge face"))?;
            let edge_id = u32::try_from(id).map_err(|_| unsupported("edge index overflow"))?;
            push(
                pieces,
                group,
                use_.face as usize,
                vec![DisplayGuidePoint::Edge { edge: edge_id, parameter: a }, DisplayGuidePoint::Edge { edge: edge_id, parameter: b }],
            )?;
        }
        Ok(())
    }
    fn project(&self, face: usize, point: Vec3, hint: Option<[f64; 2]>) -> Result<Node> {
        let geometry = self.surfaces.get(face).ok_or_else(|| unsupported("missing native chart"))?;
        let domain = self.domains.get(face).ok_or_else(|| unsupported("missing native chart domain"))?;
        let _ = domain;
        let parameters = scx_read::project(&geometry.surface, point, hint, f64::INFINITY).ok_or_else(|| unsupported("chart projection failed"))?;
        let point = scx_read::surface_point(&geometry.surface, parameters[0], parameters[1]);
        if !point.is_finite() {
            return Err(unsupported("chart projection was nonfinite"));
        }
        Ok(Node { face, uv: parameters, point, anchor: None })
    }
    fn rounding(&self, node: Node) -> Result<f64> {
        let geometry = self.surfaces.get(node.face).ok_or_else(|| unsupported("missing chart"))?;
        let domain = self.domains.get(node.face).ok_or_else(|| unsupported("missing domain"))?;
        let (_, du, dv) =
            scx_read::surface_derivs(&geometry.surface, node.uv[0], node.uv[1]).ok_or_else(|| unsupported("chart derivatives failed"))?;
        let scale = [0, 1].map(|d| domain.range[d].map_or(node.uv[d].abs(), |(a, b)| a.abs().max(b.abs()).max(b - a)));
        let rounding = 1024.0 * f64::EPSILON * (node.point.len() + du.len() * scale[0] + dv.len() * scale[1]);
        if !rounding.is_finite() || !du.is_finite() || !dv.is_finite() {
            return Err(unsupported("nonfinite chart identity bound"));
        }
        Ok(rounding)
    }
    fn identify(&self, point: Vec3) -> Result<Node> {
        let mut candidates = Vec::new();
        for face in 0..self.surfaces.len() {
            let node = self.project(face, point, None)?;
            let distance = node.point.dist(point);
            if distance <= self.rounding(node)? {
                candidates.push(node);
            }
        }
        let first = *candidates.first().ok_or_else(|| unsupported("guide station has no roundoff-qualified chart owner"))?;
        if candidates.len() > 1 {
            let DisplayGuidePoint::Edge { edge, parameter } = self.station(first)? else {
                return Err(unsupported("coincident charts do not have one topological boundary station"));
            };
            let record = &self.rec;
            let first_edge = record.edges.get(edge as usize).ok_or_else(|| unsupported("missing shared station edge"))?;
            let vertex = |edge: &RecEdge<'_>, t| edge.vertex_at(t);
            for &candidate in candidates.iter().skip(1) {
                let DisplayGuidePoint::Edge { edge: other, parameter: t } = self.station(candidate)? else {
                    return Err(unsupported("overlapping chart interiors do not establish an owner"));
                };
                let other_edge = record.edges.get(other as usize).ok_or_else(|| unsupported("missing coincident station edge"))?;
                let same_vertex = vertex(first_edge, parameter).is_some() && vertex(first_edge, parameter) == vertex(other_edge, t);
                let scale = parameter.abs().max(t.abs()).max(first_edge.interval[1] - first_edge.interval[0]);
                let same_edge = edge == other && (parameter - t).abs() <= 64.0 * f64::EPSILON * scale;
                if !same_vertex && !same_edge {
                    return Err(unsupported("coincident chart owners do not share the same native edge or vertex station"));
                }
            }
        }
        Ok(first)
    }
    fn station(&self, node: Node) -> Result<DisplayGuidePoint> {
        if let Some(anchor) = node.anchor {
            return Ok(anchor);
        }
        let face = self.rec.faces.get(node.face).ok_or_else(|| unsupported("missing face record"))?;
        let [edges] = face.loops.as_slice() else { return Err(unsupported("requires one chart loop")) };
        let mut boundary = Vec::new();
        for use_ in edges {
            let edge = self.rec.edges.get(use_.edge as usize).ok_or_else(|| unsupported("missing edge record"))?;
            let parameter = edge_parameter(use_.pcurve, edge.interval, node.uv)?;
            if parameter < edge.interval[0] || parameter > edge.interval[1] {
                continue;
            }
            let on = edge.curve.and_then(|c| scx_read::curve_point(c, parameter)).ok_or_else(|| unsupported("edge does not evaluate"))?;
            if on.dist(node.point) <= self.rounding(node)? {
                boundary.push((use_.edge, parameter));
            }
        }
        if let Some(&(edge, parameter)) = boundary.first() {
            // At a true corner several uses share the same native vertex. The
            // fixed prefix uses that vertex's exact point on every incident face.
            for &(other, t) in boundary.iter().skip(1) {
                let record = &self.rec;
                let a = record.edges.get(edge as usize).ok_or_else(|| unsupported("missing edge"))?;
                let b = record.edges.get(other as usize).ok_or_else(|| unsupported("missing edge"))?;
                let vertex = |edge: &RecEdge<'_>, t| edge.vertex_at(t);
                if vertex(a, parameter).is_none() || vertex(a, parameter) != vertex(b, t) {
                    return Err(unsupported("ambiguous boundary station"));
                }
            }
            return Ok(DisplayGuidePoint::Edge { edge, parameter });
        }
        Ok(DisplayGuidePoint::Surface(node.uv))
    }
    fn transition(&self, a: Node, b: Node) -> Result<(u32, f64)> {
        let record = &self.rec;
        let adjacent: Vec<_> = record
            .edges
            .iter()
            .enumerate()
            .filter(|(_, edge)| {
                edge.uses.iter().any(|use_| use_.face as usize == a.face) && edge.uses.iter().any(|use_| use_.face as usize == b.face)
            })
            .collect();
        let [(edge_id, edge)] = adjacent.as_slice() else { return Err(unsupported("chart transition does not have one exact shared edge")) };
        let use_for = |face: usize| -> Result<&scx_read::RecUse<'_>> {
            let face = record.faces.get(face).ok_or_else(|| unsupported("missing transition face"))?;
            let mut uses = face.loops.iter().flatten().filter(|use_| use_.edge as usize == *edge_id);
            let use_ = uses.next().ok_or_else(|| unsupported("missing transition pcurve"))?;
            if uses.next().is_some() {
                return Err(unsupported("ambiguous transition pcurve"));
            }
            Ok(use_)
        };
        let (left_use, right_use) = (use_for(a.face)?, use_for(b.face)?);
        let (left, right, _) = self.transition_feet(a, b)?;
        let (lp, rp) = (edge_parameter(left_use.pcurve, edge.interval, left.uv)?, edge_parameter(right_use.pcurve, edge.interval, right.uv)?);
        let parameter = (0.5 * lp + 0.5 * rp).clamp(edge.interval[0], edge.interval[1]);
        let point = edge.curve.and_then(|c| scx_read::curve_point(c, parameter)).ok_or_else(|| unsupported("transition curve failed"))?;
        let objective_rounding = 16.0 * f64::EPSILON.sqrt() * a.point.dist(b.point) + 4.0 * self.rounding(left)?.max(self.rounding(right)?);
        if left.point.dist(right.point) > objective_rounding
            || left.point.dist(point) > objective_rounding
            || right.point.dist(point) > objective_rounding
        {
            return Err(unsupported("projection transition does not approach its known shared edge continuously"));
        }
        for (face, use_) in [(a.face, left_use), (b.face, right_use)] {
            let parameters = use_.pcurve.and_then(|c| pcurve_eval(c, parameter)).ok_or_else(|| unsupported("transition pcurve failed"))?;
            let geometry = self.surfaces.get(face).ok_or_else(|| unsupported("missing transition chart"))?;
            let candidate =
                Node { face, uv: parameters, point: scx_read::surface_point(&geometry.surface, parameters[0], parameters[1]), anchor: None };
            if candidate.point.dist(point) > self.rounding(candidate)? {
                return Err(unsupported("exact transition pcurves disagree on the canonical edge station"));
            }
        }
        Ok((u32::try_from(*edge_id).map_err(|_| unsupported("edge index overflow"))?, parameter))
    }
}

/// The two exact endpoints of one intrinsically closed source edge name the
/// same original vertex. A split native interval can require the other endpoint
/// description. No interior parameter, open edge, or nearby value is rewritten.
pub(in crate::forms) fn rim_parameter(source: &RecEdge<'_>, value: f64, interval: [f64; 2]) -> Option<f64> {
    if !value.is_finite() || !interval.iter().all(|value| value.is_finite()) || interval[0] >= interval[1] {
        return None;
    }
    if value >= interval[0] && value <= interval[1] {
        return Some(value);
    }
    if source.vertices[0] != source.vertices[1] {
        return None;
    }
    let alternative = if value == source.interval[0] {
        source.interval[1]
    } else if value == source.interval[1] {
        source.interval[0]
    } else {
        return None;
    };
    (alternative.is_finite() && (alternative == interval[0] || alternative == interval[1])).then_some(alternative)
}

/// Coordinate on an already identified pcurve over the edge's `interval`: a straight one, or
/// the line in angle an arc's side is on its chart, each inverted in closed form. This never
/// chooses an edge.
fn edge_parameter(curve: Option<&scx_curve::Curve2>, [low, high]: [f64; 2], point: [f64; 2]) -> Result<f64> {
    let curve = curve.ok_or_else(|| unsupported("requires linear chart pcurves"))?;
    if !low.is_finite() || !high.is_finite() || low >= high {
        return Err(unsupported("invalid pcurve interval"));
    }
    // A rational line runs its chord at another pace, by its weights at the interval's own
    // ends: the interval can be a part of the knots' span.
    let [first, last] = match curve {
        scx_curve::Curve2::Line(_) => [1.0, 1.0],
        scx_curve::Curve2::Nurbs(n) if n.degree() == 1 && n.points().len() == 2 => match n.weights() {
            Some(&[a, b]) => {
                let &[_, start, end, _] = n.knots() else { return Err(unsupported("requires a clamped chart line")) };
                [low, high].map(|t| {
                    let s = (t - start) / (end - start);
                    a * (1.0 - s) + b * s
                })
            }
            _ => [1.0, 1.0],
        },
        scx_curve::Curve2::AngleLine(l) => {
            // An end's own coordinate is that end exactly.
            let end = [low, high].into_iter().find(|&t| pcurve_eval(curve, t) == Some(point));
            return Ok(end.unwrap_or_else(|| l.parameter(scx_num::vector2d::Point2::new(point[0], point[1]))));
        }
        _ => return Err(unsupported("requires a straight or arc chart pcurve")),
    };
    let (a, b) = (curve.point(low), curve.point(high));
    let [dx, dy] = [b.x - a.x, b.y - a.y];
    let length = dx * dx + dy * dy;
    if !length.is_finite() || length <= 0.0 {
        return Err(unsupported("degenerate pcurve"));
    }
    let share = ((point[0] - a.x) * dx + (point[1] - a.y) * dy) / length;
    let fraction = if first == last { share } else { share * first / (last + share * (first - last)) };
    Ok(if fraction == 0.0 {
        low
    } else if fraction == 1.0 {
        high
    } else {
        low + fraction * (high - low)
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use scx_num::vector3d::{Point3, Vec3 as Direction};

    /// A square rim of side `side`, its quilt's outer edges cut `2^-50` of the rim before the
    /// corner at 1/4 and before 3/8, with controls at 0, 1/4, 3/8 and 5/8.
    fn check(side: f64, joined: bool) {
        let unit = kernel::box_solid(Vec3::ZERO, Vec3::new(1.0, 1.0, 1.0)).unwrap();
        let template = kernel::edge_geometry(&unit, &[0]).unwrap().remove(0);
        let corners = [[0.0, 0.0], [side, 0.0], [side, side], [0.0, side]];
        let ways = [[1.0, 0.0], [0.0, 1.0], [-1.0, 0.0], [0.0, -1.0]];
        let curves: Vec<_> = corners
            .iter()
            .zip(ways)
            .map(|(p, d)| scx_curve::Curve::Line(scx_curve::Line::new(Point3::new(p[0], p[1], 0.0), Direction::new(d[0], d[1], 0.0)).unwrap()))
            .collect();
        let geometry = curves
            .iter()
            .map(|curve| {
                let mut line = template.clone();
                (line.curve, line.range) = (curve.clone(), [0.0, side]);
                line
            })
            .collect();
        let support = BoundarySupport::new(geometry, None, None, vec![0, 1, 2, 3]).unwrap();
        assert_eq!(support.length(), 4.0 * side);
        let edge = |curve: usize, interval, vertices| RecEdge {
            vertices,
            interval,
            curve: Some(&curves[curve]),
            uses: vec![scx_read::RecEdgeUse { face: 0, r#loop: 0, position: 0 }],
        };
        let source =
            Rec { vertices: Vec::new(), edges: (0..4u32).map(|i| edge(i as usize, [0.0, side], [i, (i + 1) % 4])).collect(), faces: Vec::new() };
        let nudge = 0.5f64.det_powi(50);
        let cut = |fraction: f64| support.original_parameter(&support.coordinate(fraction).unwrap()).unwrap();
        let (corner_cut, middle_cut) = (cut(0.25 - nudge), cut(0.375 - nudge));
        assert_eq!((corner_cut, middle_cut), ((0, side - 4.0 * side * nudge), (1, 0.5 * side - 4.0 * side * nudge)));
        let rec = Rec {
            vertices: Vec::new(),
            edges: vec![
                edge(0, [0.0, corner_cut.1], [0, 4]),
                edge(0, [corner_cut.1, side], [4, 1]),
                edge(1, [0.0, middle_cut.1], [1, 5]),
                edge(1, [middle_cut.1, side], [5, 2]),
                edge(2, [0.0, side], [2, 3]),
                edge(3, [0.0, side], [3, 0]),
            ],
            faces: Vec::new(),
        };
        let source_edges = [0, 0, 1, 1, 2, 3].map(Some).to_vec();
        let zone = scx_num::units::Resolution::DEFAULT.zone().mm();
        let atlas = Atlas { rec, source_edges, surfaces: Vec::new(), domains: Vec::new(), zone };
        let rim = QuiltRim { support, ring: vec![0, 1, 2, 3], coordinates: [(0, 0.0), (1, 0.25), (2, 0.375), (3, 0.625)].into(), reverse: false };
        // A place by its vertex, or by its source edge and parameter.
        let place = |point: DisplayGuidePoint| {
            let DisplayGuidePoint::Edge { edge, parameter } = point else { panic!("a rim station is on an edge") };
            let native = &atlas.rec.edges[edge as usize];
            native.vertex_at(parameter).map_or((atlas.source_edges[edge as usize], parameter), |vertex| (None, f64::from(vertex)))
        };
        let walk = |logical: [usize; 2]| {
            let (start, span) = rim.arc(logical).unwrap().unwrap();
            let (mut pieces, mut group) = (Vec::new(), Vec::new());
            atlas.perimeter(&rim, logical, [start, span], &mut pieces, &mut group).unwrap();
            let mut places: Vec<_> = pieces.iter().flat_map(|piece| piece.points.iter().copied().map(place)).collect();
            places.dedup();
            places
        };
        let (corner, before_corner, before_middle) = ((None, 1.0), (None, 4.0), (None, 5.0));
        let control = |id| place(atlas.fixed_station(&source, &rim, id).unwrap().unwrap());
        assert_eq!(control(1), corner);
        assert_eq!(control(2), if joined { before_middle } else { (Some(1), 0.5 * side) });
        for (a, b) in [(0, 1), (1, 2), (2, 3), (3, 0)] {
            let places = walk([a, b]);
            assert_eq!([places[0], places[places.len() - 1]], [control(a), control(b)], "the rim's guide ends where the guides meeting it do");
            let mut back = walk([b, a]);
            back.reverse();
            assert_eq!(back.first(), places.first());
            assert_eq!(back.last(), places.last());
        }
        let first = walk([0, 1]);
        assert_eq!(first[first.len() - 2..], [before_corner, corner], "two native vertices stay two");
        let second = walk([1, 2]);
        assert_eq!(second.iter().filter(|&&place| place == before_middle).count(), 1);
        assert_eq!(second[second.len() - 1] == before_middle, joined);
    }

    #[test]
    fn a_control_is_a_native_vertex_only_within_rounding_and_the_resolution() {
        // 2^-50 of the rim is 2^-42 mm here, a rounding.
        check(64.0, true);
        // The same fractions, 2^-10 mm apart on a rim of 2^40 mm: a real length.
        check(2.0f64.det_powi(38), false);
    }

    #[test]
    fn a_rational_chart_line_is_inverted_on_a_part_of_its_knots() {
        // x = 3t / (1 + 2t) over [0, 1], weights 1 and 3.
        let knots = scx_nurbs::KnotVector::new(1, vec![0.0, 0.0, 1.0, 1.0]).unwrap();
        let line = scx_nurbs::NurbsCurve::<2>::from_homogeneous(knots, vec![[0.0, 0.0], [3.0, 0.0]], vec![1.0, 3.0]).unwrap();
        let curve = scx_curve::Curve2::Nurbs(std::sync::Arc::new(line));
        for interval in [[0.0, 1.0], [0.25, 0.75], [0.25, 1.0]] {
            for t in [0.25, 0.5, 0.625, 0.75] {
                let found = edge_parameter(Some(&curve), interval, [3.0 * t / (1.0 + 2.0 * t), 0.0]).unwrap();
                assert!((found - t).abs() < 1e-15, "{found} for {t} on {interval:?}");
            }
        }
    }
}
