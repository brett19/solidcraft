//! The bounded existing sketch-import projection of the shared typed DXF file.
//! Source records retain actual DXF fields. No Geom2 or token cache is stored.

use super::*;
use crate::{DxfFileEntity, DxfVertex};
use solidcraft_kernel::dxf::wire::{self, NoArc};
use solidcraft_math::det::DetMath;
use solidcraft_values::Vec3;

struct SourceBudget {
    bytes: usize,
    limit: usize,
    work: usize,
}

impl SourceBudget {
    fn new(pair_count: usize, input_bytes: usize) -> Result<Self> {
        // Each numeric pair can produce at most one Vec2-sized payload and
        // retained text is bounded by the admitted input. This derives an
        // allocation allowance from the actual token stream, not caller counts.
        let limit = pair_count
            .checked_mul(32)
            .and_then(|n| input_bytes.checked_mul(2).and_then(|b| n.checked_add(b)))
            .ok_or_else(|| IoError::Invalid("DXF source payload budget overflow".into()))?;
        Ok(Self { bytes: 0, limit, work: 0 })
    }
    fn charge(&mut self, count: usize, item_size: usize) -> Result<()> {
        self.bytes = self
            .bytes
            .checked_add(count.checked_mul(item_size).ok_or_else(|| IoError::Invalid("DXF source payload overflow".into()))?)
            .filter(|n| *n <= self.limit)
            .ok_or_else(|| IoError::Invalid("DXF source payload budget exceeded".into()))?;
        Ok(())
    }
    fn copied(&mut self, count: usize) -> Result<()> {
        visit(&mut self.work, count)
    }
    fn points(&mut self, entity: &Ent, x: i32, y: i32, k: f64) -> Result<Vec<Vec2>> {
        let count = entity.f.iter().filter(|(code, _)| *code == x).count();
        if count != entity.f.iter().filter(|(code, _)| *code == y).count() {
            return Ok(Vec::new());
        }
        self.charge(count, std::mem::size_of::<Vec2>())?;
        self.copied(count)?;
        let mut points = Vec::new();
        points.try_reserve_exact(count).map_err(|_| IoError::Invalid("DXF source point allocation failed".into()))?;
        points.extend(
            entity
                .f
                .iter()
                .filter(|(code, _)| *code == x)
                .zip(entity.f.iter().filter(|(code, _)| *code == y))
                .map(|((_, x), (_, y))| Vec2::new(*x * k, *y * k)),
        );
        Ok(points)
    }
    fn numbers(&mut self, entity: &Ent, code: i32) -> Result<Vec<f64>> {
        let count = entity.f.iter().filter(|(c, _)| *c == code).count();
        self.charge(count, std::mem::size_of::<f64>())?;
        self.copied(count)?;
        let mut numbers = Vec::new();
        numbers.try_reserve_exact(count).map_err(|_| IoError::Invalid("DXF source value allocation failed".into()))?;
        numbers.extend(entity.f.iter().filter(|(c, _)| *c == code).map(|(_, v)| *v));
        Ok(numbers)
    }
}

/// Parse once into the common owned file, under the explicitly named existing
/// sketch-import admission. Strict read_dxf_file admission remains unchanged.
pub(super) fn read(parsed: ParsedDxf, input_bytes: usize) -> Result<DxfFile<DxfShape>> {
    let p = parsed.pairs;
    let mut budget = SourceBudget::new(p.len(), input_bytes)?;
    let k = units_scale(&p);
    let start = p.iter().position(|(c, v)| *c == 2 && v == "ENTITIES").ok_or_else(|| IoError::Invalid("no ENTITIES section".into()))?;
    let mut file = DxfFile::for_sketch_import()?;
    if let Some(bs) = p.iter().position(|(c, v)| *c == 2 && v == "BLOCKS") {
        let mut current: Option<(String, Vec2, Vec<Ent>)> = None;
        for entity in section(&p, bs)? {
            match entity.kind.as_str() {
                "BLOCK" => {
                    let base = Vec2::new(entity.get(10).unwrap_or(0.0) * k, entity.get(20).unwrap_or(0.0) * k);
                    let name = entity.text(2).unwrap_or("");
                    budget.charge(name.len(), 1)?;
                    current = Some((owned_source(name)?, base, Vec::new()));
                }
                "ENDBLK" => {
                    if let Some((name, base, list)) = current.take() {
                        let entities = records(list, k, &mut file, &mut budget)?;
                        file.insert_source_block(name, base, entities)?;
                    }
                }
                _ => {
                    if let Some((_, _, list)) = current.as_mut() {
                        list.try_reserve(1).map_err(|_| IoError::Invalid("DXF block record allocation failed".into()))?;
                        list.push(entity);
                    }
                }
            }
        }
    }
    for entity in records(section(&p, start)?, k, &mut file, &mut budget)? {
        file.push_import_record(entity)?;
    }
    file.set_source_work(budget.work);
    Ok(file)
}

/// A text's angle in degrees. TEXT holds it in group 50, in degrees; MTEXT's group 50 is in
/// radians (DXF reference, MTEXT). MTEXT holds the direction its lines run
/// in as the vector 11/21, which is how a rotated one is written; with a group 50 as well, the
/// later of the two in the record is the one that counts (DXF reference, MTEXT).
fn text_angle_deg(entity: &Ent) -> f64 {
    let rotation = entity.get(50).map(|r| if entity.kind == "MTEXT" { r.to_degrees() } else { r });
    let vector = match (entity.get(11), entity.get(21)) {
        (Some(x), Some(y)) if entity.kind == "MTEXT" && (x != 0.0 || y != 0.0) => Vec2::new(x, y).angle().to_degrees(),
        _ => return rotation.unwrap_or(0.0),
    };
    let position = |code| entity.f.iter().position(|(field, _)| *field == code);
    match rotation {
        Some(rotation) if position(50) > position(11) => rotation,
        _ => vector,
    }
}

fn owned_source(text: &str) -> Result<String> {
    let mut owned = String::new();
    owned.try_reserve_exact(text.len()).map_err(|_| IoError::Invalid("DXF source string allocation failed".into()))?;
    owned.push_str(text);
    Ok(owned)
}
fn omitted(kind: &str) -> Result<DxfShape> {
    Ok(DxfShape::SourceOmitted { kind: owned_source(kind)? })
}

/// Whether the entity's own X axis runs along -X. A circle's and an arc's centre and a
/// lightweight polyline's vertices are in the entity's OCS. For a -Z normal, the DXF
/// arbitrary axis algorithm gives -X and +Y as its in-plane axes.
fn reversed_x(entity: &Ent) -> bool {
    matches!(
        (layered_number(entity, 210), layered_number(entity, 220), layered_number(entity, 230)),
        (Ok(None | Some(0.0)), Ok(None | Some(0.0)), Ok(Some(-1.0)))
    )
}

fn records(entities: Vec<Ent>, k: f64, file: &mut DxfFile<DxfShape>, budget: &mut SourceBudget) -> Result<Vec<DxfFileEntity<DxfShape>>> {
    let mut result = Vec::new();
    result.try_reserve(entities.len()).map_err(|_| IoError::Invalid("DXF typed record allocation failed".into()))?;
    let mut iter = entities.into_iter().peekable();
    while let Some(entity) = iter.next() {
        let pt = |x: f64, y: f64| Vec2::new(x * k, y * k);
        let layer_name = entity.text(8).unwrap_or("0");
        budget.charge(layer_name.len(), 1)?;
        let layer = file.import_layer_reference(layer_name)?;
        let paper = entity.get(67).is_some_and(|v| v != 0.0);
        let geometry = if paper {
            omitted(&entity.kind)?
        } else {
            match entity.kind.as_str() {
                "INSERT" => {
                    let name = entity.text(2).unwrap_or("");
                    budget.charge(name.len(), 1)?;
                    // The insertion point, the turn and the columns are in the entity's OCS. With
                    // its X axis reversed, the block placed there is mirrored in X: its X scale and
                    // its columns run the other way, and it turns the other way.
                    let side = if reversed_x(&entity) { -1.0 } else { 1.0 };
                    DxfShape::Insert {
                        block: owned_source(name)?,
                        at: pt(side * entity.get(10).unwrap_or(0.0), entity.get(20).unwrap_or(0.0)),
                        scale: Vec2::new(side * entity.get(41).unwrap_or(1.0), entity.get(42).unwrap_or(1.0)),
                        angle_deg: side * entity.get(50).unwrap_or(0.0),
                        columns: entity.get(70).unwrap_or(1.0).clamp(1.0, 10_000.0) as usize,
                        rows: entity.get(71).unwrap_or(1.0).clamp(1.0, 10_000.0) as usize,
                        column_spacing: side * entity.get(44).unwrap_or(0.0) * k,
                        row_spacing: entity.get(45).unwrap_or(0.0) * k,
                    }
                }
                "LINE" => match (entity.get(10), entity.get(20), entity.get(11), entity.get(21)) {
                    (Some(x), Some(y), Some(a), Some(b)) => DxfShape::Line(pt(x, y), pt(a, b)),
                    _ => omitted("LINE")?,
                },
                "POINT" => match (entity.get(10), entity.get(20)) {
                    (Some(x), Some(y)) => DxfShape::Point(pt(x, y)),
                    _ => omitted("POINT")?,
                },
                "CIRCLE" => match (entity.get(10), entity.get(20), entity.get(40)) {
                    (Some(x), Some(y), Some(r)) => DxfShape::Circle { c: pt(if reversed_x(&entity) { -x } else { x }, y), r: r * k },
                    _ => omitted("CIRCLE")?,
                },
                "ARC" => match (entity.get(10), entity.get(20), entity.get(40), entity.get(50), entity.get(51)) {
                    (Some(x), Some(y), Some(r), Some(a0), Some(a1)) if reversed_x(&entity) => {
                        DxfShape::SourceReversedArc { c: pt(-x, y), r: r * k, a0, a1 }
                    }
                    (Some(x), Some(y), Some(r), Some(a0), Some(a1)) => DxfShape::Arc { c: pt(x, y), r: r * k, a0, a1 },
                    _ => omitted("ARC")?,
                },
                "LWPOLYLINE" => {
                    // Mirrored in X, a bulge turns the other way.
                    let side = if reversed_x(&entity) { -1.0 } else { 1.0 };
                    let ys = budget.numbers(&entity, 20)?;
                    let count = entity.f.iter().filter(|(c, _)| *c == 10).count().min(ys.len());
                    budget.charge(count, std::mem::size_of::<DxfVertex>())?;
                    budget.copied(count)?;
                    let mut vertices: Vec<DxfVertex> = Vec::new();
                    vertices.try_reserve_exact(count).map_err(|_| IoError::Invalid("DXF source vertex allocation failed".into()))?;
                    let mut index = 0;
                    for (code, value) in &entity.f {
                        match *code {
                            10 => {
                                if let Some(y) = ys.get(index) {
                                    vertices.push(DxfVertex { at: pt(side * *value, *y), bulge: 0.0 });
                                }
                                index += 1;
                            }
                            42 => {
                                if let Some(last) = vertices.last_mut() {
                                    last.bulge = side * *value;
                                }
                            }
                            _ => {}
                        }
                    }
                    DxfShape::SourcePolyline { vertices, closed: entity.get(70).is_some_and(|v| (v as i64) & 1 == 1) }
                }
                "POLYLINE" => {
                    // Group 70 says what the VERTEX records are (DXF reference, POLYLINE and
                    // VERTEX): a polygon mesh (16) or a polyface mesh (64) is a surface, whose
                    // records are not the corners of one line; a spline-fit polyline keeps the
                    // control points of its frame (VERTEX flag 16) beside the points of its curve.
                    let flag = |record: &Ent, bits: i64| record.get(70).is_some_and(|v| (v as i64) & bits != 0);
                    let mesh = flag(&entity, 16 | 64);
                    // A 2D polyline's vertices are in its OCS, mirrored in X (and its bulges
                    // turned the other way) when the Z axis is reversed; a 3D polyline's (8) are not.
                    let side = if reversed_x(&entity) && !flag(&entity, 8) { -1.0 } else { 1.0 };
                    let mut vertices = Vec::new();
                    while iter.peek().is_some_and(|v| v.kind == "VERTEX") {
                        let Some(vertex) = iter.next() else { break };
                        if mesh || flag(&vertex, 16) {
                            continue;
                        }
                        if let (Some(x), Some(y)) = (vertex.get(10), vertex.get(20)) {
                            budget.charge(1, std::mem::size_of::<DxfVertex>())?;
                            budget.copied(1)?;
                            vertices.try_reserve(1).map_err(|_| IoError::Invalid("DXF source vertex allocation failed".into()))?;
                            vertices.push(DxfVertex { at: pt(side * x, y), bulge: side * vertex.get(42).unwrap_or(0.0) });
                        }
                    }
                    if iter.peek().is_some_and(|v| v.kind == "SEQEND") {
                        iter.next();
                    }
                    if mesh { omitted("POLYLINE")? } else { DxfShape::SourcePolyline { vertices, closed: flag(&entity, 1) } }
                }
                "ELLIPSE" => match (entity.get(10), entity.get(20), entity.get(11), entity.get(21), entity.get(40)) {
                    (Some(x), Some(y), Some(mx), Some(my), Some(ratio)) => {
                        // Centre and major axis are in world coordinates, but the parameters run
                        // counter-clockwise about the Z axis: with it reversed, the arc from t0 to t1
                        // is the one from -t1 to -t0, mirrored about the major axis.
                        let (t0, t1) = (entity.get(41).unwrap_or(0.0), entity.get(42).unwrap_or(std::f64::consts::TAU));
                        let (t0, t1) = if reversed_x(&entity) { (-t1, -t0) } else { (t0, t1) };
                        DxfShape::SourceEllipse {
                            c: pt(x, y),
                            major: Vec2::new(mx, my) * k,
                            major_radius: Vec2::new(mx, my).len() * k,
                            ratio,
                            t0,
                            t1,
                        }
                    }
                    _ => omitted("ELLIPSE")?,
                },
                "SPLINE" => DxfShape::SourceSpline {
                    degree: entity.get(71).unwrap_or(3.0),
                    flags: entity.get(70).unwrap_or(0.0),
                    knots: budget.numbers(&entity, 40)?,
                    ctrl: budget.points(&entity, 10, 20, k)?,
                    fit: budget.points(&entity, 11, 21, k)?,
                    weights: budget.numbers(&entity, 41)?,
                },
                "TEXT" | "MTEXT" => match (entity.get(10), entity.get(20), entity.get(40), raw_text_value(&entity)?) {
                    (Some(x), Some(y), Some(height), Some(text)) => {
                        let text = text.trim();
                        budget.charge(text.len(), 1)?;
                        budget.copied(text.len())?;
                        DxfShape::Text { at: pt(x, y), height: height * k, angle_deg: text_angle_deg(&entity), text: paragraph_text(text)? }
                    }
                    _ => omitted(&entity.kind)?,
                },
                _ => omitted(&entity.kind)?,
            }
        };
        // Retain only actual source text; missing or paper-space geometry is
        // still counted by its omitted record without keeping unrelated fields.
        let source = if !paper && matches!(geometry, DxfShape::Text { .. }) {
            let mut bytes = 0;
            let source = layered_source_text(entity, k, &mut bytes)?;
            budget.charge(bytes, 1)?;
            source
        } else {
            None
        };
        result.push(file.import_record(layer, geometry, source)?);
    }
    Ok(result)
}

pub(super) fn visit(work: &mut usize, count: usize) -> Result<()> {
    *work = work.checked_add(count).filter(|n| *n <= MAX_WORK).ok_or_else(|| IoError::Invalid("the drawing is too complex".into()))?;
    Ok(())
}

pub(super) fn push(out: &mut Vec<Geom2>, geometry: Geom2) -> Result<()> {
    if out.len() >= MAX_ENTITIES {
        return Err(IoError::Invalid("the drawing is too complex".into()));
    }
    out.try_reserve(1).map_err(|_| IoError::Invalid("DXF sketch geometry allocation failed".into()))?;
    out.push(geometry);
    Ok(())
}

/// How the drawing is placed where an entity is read: the INSERTs around it, and the millimetres of
/// the sketch in one of the drawing's; and how a long SPLINE of it is read.
struct Placed {
    /// How they turn and stretch, which is one in every cell of an INSERT's array. Where they move
    /// it to is not here: that is each cell's own ([`ArcPlace::centre`]).
    inserts: Affine,
    scale: f64,
    long: LongSplines,
}

/// An ARC where one copy of it lies in the sketch.
#[derive(Clone, Copy)]
struct ArcPlace {
    /// Its centre, as far as the INSERTs round it have been applied.
    centre: Vec2,
    /// How the INSERTs round it turn and stretch it. Where they move it to is in `centre`.
    inserts: Affine,
    /// Its radius as written, and whether its Z axis points down: its own x axis is then the drawing's -x.
    radius: f64,
    reversed: bool,
    /// Its angles (degrees) as they are written: whether they make a whole turn is told from no others.
    degrees: [f64; 2],
}

/// The pieces a stretched arc is sampled in.
const STRETCHED_PIECES: u32 = 32;

impl ArcPlace {
    /// A direction or a length of its own frame, as it lies in the sketch.
    fn own(&self, v: Vec2) -> Vec2 {
        self.inserts.v(if self.reversed { Vec2::new(-v.x, v.y) } else { v })
    }

    /// Whether it runs clockwise in the sketch.
    fn mirrored(&self) -> bool {
        self.reversed != (self.inserts.det() < 0.0)
    }

    /// Its circle's radius, for the gap between its ends to be as wide as it is in the sketch. The INSERTs
    /// stretch the gap as they stretch the direction it runs in, square to the radius at its middle: by
    /// their scale where that is even, and where it is not, by the length of the gap of the ellipse arc
    /// they make.
    fn gap_radius(&self) -> f64 {
        let turn = wire::Turn::of(self.degrees);
        let radius = self.radius * self.own(turn.at(-0.5 * turn.left_out).perp()).len();
        // Flattened square to its gap it has a height still: its gap is none, its radius is not.
        if radius == 0.0 && self.radius > 0.0 && self.inserts.uniform().is_none() { f64::MIN_POSITIVE } else { radius }
    }

    /// As scx reads it there, with the radius of [`Self::gap_radius`]: its circle where it is a whole turn
    /// or its ends all but meet in the sketch, nothing where it has no length. Where the INSERTs stretch
    /// it unevenly only the gap is right, not where its points lie.
    fn read(&self, scale: f64) -> std::result::Result<wire::Arc, NoArc> {
        let frame = wire::ObjectFrame::placed(self.centre, self.own(Vec2::new(1.0, 0.0)), self.mirrored()).ok_or(NoArc::BadValue)?;
        frame.arc(Vec3::ZERO, self.gap_radius(), self.degrees, scale)
    }

    /// What it draws there, every point of it placed once and from the angles as written, and whether a
    /// sketch cannot tell its ends apart: an arc with the ends scx reads, or a spline through points of
    /// the ellipse arc it is stretched to. An arc whose points are one point there, or that has an end at
    /// its centre, is too small.
    fn drawn(&self, scale: f64) -> std::result::Result<(Geom2, bool), NoArc> {
        if self.inserts.uniform().is_none() {
            return self.stretched();
        }
        let read = self.read(scale)?;
        let (Some([start, ..]), Some([.., end])) = (read.pieces.first(), read.pieces.last()) else { return Err(NoArc::BadValue) };
        let [start, end] = [start, end].map(|p| Vec2::new(p.x, p.y));
        // A sketch's arc has a centre as well, which none of the three points scx asks about is.
        if start == self.centre || end == self.centre {
            return Err(NoArc::TooSmall);
        }
        // It runs counter-clockwise.
        let (a, b) = if self.mirrored() { (end, start) } else { (start, end) };
        Ok((Geom2::Arc { c: self.centre, a, b }, read.ends_lost))
    }

    /// [`Self::drawn`] where the INSERTs stretch it unevenly. It is too small only where all its points are
    /// one: two that differ draw something.
    fn stretched(&self) -> std::result::Result<(Geom2, bool), NoArc> {
        let turn = wire::Turn::of(self.degrees);
        let at = |i: u32| {
            let way = if i == STRETCHED_PIECES { turn.end() } else { turn.at(turn.sweep * (f64::from(i) / f64::from(STRETCHED_PIECES))) };
            self.centre + self.own(way * self.radius)
        };
        let mut pts: Vec<Vec2> = (0..=STRETCHED_PIECES).map(at).collect();
        // It runs counter-clockwise in the drawing it is written in.
        if self.reversed {
            pts.reverse();
        }
        let (Some(&first), Some(&last)) = (pts.first(), pts.last()) else { return Err(NoArc::BadValue) };
        if !pts.iter().all(|p| p.is_finite()) {
            return Err(NoArc::BadValue);
        }
        if pts.iter().all(|p| *p == first) {
            return Err(NoArc::TooSmall);
        }
        // Its gap is no circle's writer's to close (`Drawn::arc` asked), so its ends are apart in the file.
        let ends_lost = turn.sweep > 180.0 && first == last;
        Ok((Geom2::Spline { pts, control: false, degree: 3 }, ends_lost))
    }
}

/// What records draw, and which of it has still to be drawn where it lies.
#[derive(Default)]
struct Drawn {
    geometry: Vec<Geom2>,
    /// What is known of the arcs wherever they lie.
    arcs: crate::ArcNotes,
    /// The arcs that are drawn once their place is known, by the index of what stands for each in
    /// `geometry`, ascending.
    open: Vec<(usize, ArcPlace)>,
}

impl Drawn {
    /// An ARC. A circle, or an arc of no length or with a bad value, is that in every copy. Any other is
    /// drawn, and asked whether its points are apart, for each copy where it lies ([`Self::placed`]).
    fn arc(&mut self, arc: ArcPlace, scale: f64) -> Result<()> {
        let c = arc.centre;
        let read = ArcPlace { centre: Vec2::ZERO, ..arc }.read(scale);
        match read {
            Ok(wire::Arc { whole: true, .. }) => {
                self.arcs.count(&read);
                push(&mut self.geometry, Geom2::Circle(c, arc.radius))
            }
            Err(NoArc::SameAngle | NoArc::BadValue) => {
                self.arcs.count(&read);
                Ok(())
            }
            Ok(_) | Err(NoArc::TooSmall) => {
                self.open.try_reserve(1).map_err(|_| IoError::Invalid("DXF arc record allocation failed".into()))?;
                self.open.push((self.geometry.len(), arc));
                // It stands for the arc, and is charged for as one, in the copies an INSERT makes.
                push(&mut self.geometry, Geom2::Arc { c, a: c, b: c })
            }
        }
    }

    /// The drawing, each open arc drawn where its copy lies: one whose points are one there is left out,
    /// and counted.
    fn placed(self, scale: f64) -> Drawing2 {
        let Self { mut geometry, mut arcs, open } = self;
        let mut open = open.into_iter().peekable();
        let mut index = 0;
        geometry.retain_mut(|geometry| {
            let arc = open.next_if(|(at, _)| *at == index);
            index += 1;
            let Some((_, arc)) = arc else { return true };
            // perf: every arc that is no circle is read twice, and one stretched unevenly is sampled
            // twice: an INSERT's copies of what stands for it are sampled as an arc is.
            match arc.drawn(scale) {
                Ok((drawn, ends_lost)) => {
                    *geometry = drawn;
                    arcs.count_ends_lost(ends_lost);
                    true
                }
                Err(e) => {
                    arcs.count(&Err(e));
                    false
                }
            }
        });
        Drawing2 { geometry, arcs, left_out: Vec::new() }
    }
}

impl DxfFile<DxfShape> {
    /// Project the actual imported source records for the sketch consumer.
    /// Block expansion and metadata interpretation happen here, once per call.
    pub fn sketch_geometry(&self) -> Result<Vec<Geom2>> {
        self.sketch_drawing(1.0, LongSplines::Whole).map(|d| d.geometry)
    }

    /// [`Self::sketch_geometry`] for a drawing that will be placed at `scale`, and what it has to say
    /// of its arcs. The geometry is not scaled by it: it tells how wide an ARC's gap will be in the
    /// sketch, and so whether the ARC is a circle its writer did not close.
    pub fn sketch_drawing(&self, scale: f64, long: LongSplines) -> Result<Drawing2> {
        project(self, scale, long)
    }
}

/// The entities at the top of `file` that a sketch does not take, by DXF type name, with how many
/// of each. An ARC that is read and draws nothing is not among them: [`Drawing2::arcs`] has it.
fn left_out(file: &DxfFile<DxfShape>) -> Vec<(String, usize)> {
    let mut left_out: std::collections::BTreeMap<String, usize> = std::collections::BTreeMap::new();
    for entity in file.entities() {
        if let DxfShape::SourceOmitted { kind } = entity.geometry() {
            *left_out.entry(kind.clone()).or_insert(0) += 1;
        }
    }
    left_out.into_iter().collect()
}

fn project(file: &DxfFile<DxfShape>, scale: f64, long: LongSplines) -> Result<Drawing2> {
    if !file.is_sketch_import() {
        return Err(IoError::Invalid("sketch source projection requires SketchImport admission".into()));
    }
    let mut out = Drawn::default();
    let mut work = file.source_work();
    let placed = Placed { inserts: Affine::IDENTITY, scale, long };
    project_records(file, file.entities(), 0, &placed, &mut out, &mut work)?;
    Ok(Drawing2 { left_out: left_out(file), ..out.placed(scale) })
}

fn project_records(
    file: &DxfFile<DxfShape>,
    records: &[DxfFileEntity<DxfShape>],
    depth: usize,
    placed: &Placed,
    drawn: &mut Drawn,
    work: &mut usize,
) -> Result<()> {
    for entity in records {
        visit(work, 1)?;
        let out = &mut drawn.geometry;
        match entity.geometry() {
            DxfShape::SourceOmitted { .. } => {}
            DxfShape::Insert { block, at, scale, angle_deg, columns, rows, column_spacing, row_spacing } => {
                let Some(block) = file.source_block(block) else { continue };
                if depth >= MAX_BLOCK_DEPTH {
                    continue;
                }
                let rot = angle_deg.to_radians();
                // Translation varies across cells; linear scale/rotation does not.
                let transform = Affine::insert(*at, block.base(), scale.x, scale.y, rot);
                let mut inner = Drawn::default();
                let within = Placed { inserts: placed.inserts.after(&transform), ..*placed };
                project_records(file, block.entities(), depth + 1, &within, &mut inner, work)?;
                let cells = columns.checked_mul(*rows).ok_or_else(|| IoError::Invalid("DXF INSERT array count overflow".into()))?;
                drawn.arcs.add(&inner.arcs, cells);
                let Drawn { geometry: inner, open, .. } = inner;
                if inner.is_empty() {
                    continue;
                }
                let output = cells.checked_mul(inner.len()).ok_or_else(|| IoError::Invalid("DXF INSERT output count overflow".into()))?;
                if cells > MAX_ENTITIES || output > MAX_ENTITIES || out.len().checked_add(output).is_none_or(|n| n > MAX_ENTITIES) {
                    return Err(IoError::Invalid("the drawing is too complex".into()));
                }
                visit(work, cells)?;
                // Charge-check every variable copy before the first cell can allocate an expanded
                // spline/text/sample array.
                let mut per_cell = 0usize;
                for geometry in &inner {
                    per_cell = per_cell
                        .checked_add(transform.copy_work(geometry))
                        .ok_or_else(|| IoError::Invalid("DXF INSERT payload work overflow".into()))?;
                }
                let copied = per_cell.checked_mul(cells).ok_or_else(|| IoError::Invalid("DXF INSERT payload work overflow".into()))?;
                if work.checked_add(copied).is_none_or(|n| n > MAX_WORK) {
                    return Err(IoError::Invalid("the drawing is too complex: INSERT copied payload exceeds work budget".into()));
                }
                out.try_reserve(output).map_err(|_| IoError::Invalid("DXF INSERT output allocation failed".into()))?;
                // No more than `output`: each is one of `inner`.
                let copies = cells.saturating_mul(open.len());
                drawn.open.try_reserve(copies).map_err(|_| IoError::Invalid("DXF INSERT arc allocation failed".into()))?;
                for r in 0..*rows {
                    for c in 0..*columns {
                        let off = Vec2::from_angle(rot) * (*column_spacing * c as f64) + Vec2::from_angle(rot).perp() * (*row_spacing * r as f64);
                        let transform = Affine::insert(*at + off, block.base(), scale.x, scale.y, rot);
                        let first = out.len();
                        for geometry in &inner {
                            transform.apply(geometry, out, work)?;
                        }
                        drawn.open.extend(open.iter().map(|(at, arc)| (first + at, ArcPlace { centre: transform.p(arc.centre), ..*arc })));
                    }
                }
            }
            DxfShape::Line(a, b) => push(out, Geom2::Line(*a, *b))?,
            DxfShape::Point(p) => push(out, Geom2::Point(*p))?,
            DxfShape::Circle { c, r } => push(out, Geom2::Circle(*c, *r))?,
            DxfShape::Arc { c, r, a0, a1 } => {
                let arc = ArcPlace { centre: *c, inserts: placed.inserts, radius: *r, reversed: false, degrees: [*a0, *a1] };
                drawn.arc(arc, placed.scale)?;
            }
            DxfShape::SourceReversedArc { c, r, a0, a1 } => {
                let arc = ArcPlace { centre: *c, inserts: placed.inserts, radius: *r, reversed: true, degrees: [*a0, *a1] };
                drawn.arc(arc, placed.scale)?;
            }
            DxfShape::SourcePolyline { vertices, closed } => {
                let count = if *closed { vertices.len() } else { vertices.len().saturating_sub(1) };
                // Repeated INSERTs must pay for every segment examined, even
                // if coincident vertices produce no sketch geometry.
                visit(work, count)?;
                for i in 0..count {
                    let (Some(a), Some(b)) = (vertices.get(i), vertices.get((i + 1) % vertices.len())) else { continue };
                    if a.at.dist(b.at) < 1e-12 {
                        continue;
                    }
                    if let Some(geometry) = bulge_arc(a.at, b.at, a.bulge) {
                        push(out, geometry)?;
                    }
                }
            }
            DxfShape::SourceEllipse { c, major, major_radius: a, ratio, t0, t1 } => {
                let major = *c + *major;
                let sweep = (*t1 - *t0).rem_euclid(std::f64::consts::TAU);
                if sweep < 1e-9 || std::f64::consts::TAU - sweep < 1e-9 {
                    push(out, Geom2::Ellipse { c: *c, major, minor: *a * *ratio })?;
                } else {
                    let u = (major - *c) / a.max(1e-12);
                    let v = u.perp() * (*a * *ratio);
                    let at = |t: f64| *c + u * (*a * t.det_cos()) + v * t.det_sin();
                    let pieces = (sweep / std::f64::consts::FRAC_PI_2 - 1e-9).ceil().clamp(1.0, 4.0) as usize;
                    let step = sweep / pieces as f64;
                    let w = (step / 2.0).det_cos();
                    for j in 0..pieces {
                        let (from, to) = (*t0 + step * j as f64, *t0 + step * (j + 1) as f64);
                        let mid = (from + to) / 2.0;
                        let apex = *c + (u * (*a * mid.det_cos()) + v * mid.det_sin()) / w;
                        push(out, Geom2::Conic { a: at(from), apex, b: at(to), rho: w / (1.0 + w) })?;
                    }
                }
            }
            DxfShape::SourceSpline { degree, ctrl, fit, knots, weights, .. } => {
                // The file's own knots and weights give its exact curve (#9355): kept whenever they
                // are valid and differ from the evenly spaced, unweighted spline a sketch draws
                // over the points anyway. Anything else imports as before.
                if let Some(pieces) = knotted_pieces(*degree, ctrl, knots, weights, fit.len() < 2, placed.long, work) {
                    for piece in pieces {
                        push(out, piece)?;
                    }
                } else if fit.len() >= 2 {
                    push(out, Geom2::Spline { pts: copy_points(fit, work)?, control: false, degree: 3 })?;
                } else if ctrl.len() >= 2 {
                    push(
                        out,
                        Geom2::Spline { pts: copy_points(ctrl, work)?, control: true, degree: degree.clamp(1.0, MAX_BEZIER_DEGREE as f64) as u8 },
                    )?;
                }
            }
            DxfShape::Text { at, height, angle_deg, text } => {
                let raw = entity.source_text().and_then(|s| s.raw_group1());
                let mtext = entity.source_text().is_some_and(|s| s.kind() == crate::DxfTextRecordKind::MText);
                let text = if let Some(raw) = raw { legacy_text(raw.trim(), mtext, work)? } else { copy_text(text, work)? };
                let at = entity.source_text().and_then(|s| s.first_anchor_mm()).unwrap_or(*at);
                push(out, Geom2::Text { text, at, height: *height, angle: angle_deg.to_radians() })?;
            }
            _ => return Err(IoError::Invalid("not supported yet: this owned DXF shape is not an imported source record".into())),
        }
    }
    Ok(())
}

/// A SPLINE's control points, knots and weights as the exact curve they describe (#9355): one
/// [`Geom2::Nurbs`] per piece, clamped at its ends (a periodic SPLINE's open knot vector is
/// clamped to its domain exactly, by knot insertion) and split where an interior knot repeats
/// more than the degree (a gap or a break the sketch's splines can't hold). `None` when the
/// curve is the evenly spaced, unweighted spline the old import draws over the points anyway,
/// or when the knots or weights are not a valid spline: the caller imports it as before.
///
/// A spline with more control points than a sketch spline holds is split further, at its knots,
/// into pieces that each fit one; one with no valid knots of its own (and no fit points to draw
/// instead) is the evenly spaced spline the sketch draws over its points, and is split as that
/// (#10875: thinning it to the cap moved the outline off the file's curve).
fn knotted_pieces(
    degree: f64,
    ctrl: &[Vec2],
    knots: &[f64],
    weights: &[f64],
    no_fit: bool,
    long: LongSplines,
    work: &mut usize,
) -> Option<Vec<Geom2>> {
    use solidcraft_geom::bspline::{self, HPoint};
    use solidcraft_values::Vec3;
    let (n, max) = (ctrl.len(), solidcraft_values::MAX_BEZIER_DEGREE);
    if !(degree.is_finite() && degree >= 1.0 && degree <= max as f64 && degree.fract() == 0.0) {
        return None;
    }
    let split_long = long == LongSplines::Whole;
    let p = degree as usize;
    let cap = solidcraft_sketch::MAX_SPLINE_POINTS;
    if n <= p {
        return None;
    }
    let weights_ok = (weights.is_empty() || weights.len() == n) && weights.iter().all(|w| w.is_finite() && *w > 0.0);
    let even: Vec<f64>;
    let mut weights = weights;
    // Knots that never rise over the domain are no more a curve than decreasing ones.
    let rising = knots.get(p).zip(knots.get(n)).is_some_and(|(lo, hi)| hi > lo);
    let knots = if knots.len() == n + p + 1 && knots.iter().all(|k| k.is_finite()) && knots.windows(2).all(|w| w[0] <= w[1]) && rising {
        if !weights_ok {
            return None;
        }
        knots
    } else if split_long && n > cap && no_fit {
        // The sketch's own knots for these points: clamped, evenly spaced over [0, 1].
        visit(work, n + p + 1).ok()?;
        // The sketch draws these points unweighted; weights the file gave without valid knots
        // describe no curve, so they are left out too.
        weights = &[];
        even = (0..n + p + 1)
            .map(|i| {
                if i <= p {
                    0.0
                } else if i >= n {
                    1.0
                } else {
                    (i - p) as f64 / (n - p) as f64
                }
            })
            .collect();
        &even
    } else {
        return None;
    };
    let (min_w, max_w) = weights.iter().fold((f64::INFINITY, 0.0f64), |(a, b), w| (a.min(*w), b.max(*w)));
    let rational = !weights.is_empty() && max_w - min_w > 1e-12 * max_w;
    let (lo, hi) = (*knots.get(p)?, *knots.get(n)?);
    if !(hi > lo) || (hi - lo).is_infinite() {
        return None;
    }
    // Already what the old import draws: clamped, evenly spaced, unweighted. Past the cap it is
    // split all the same, unless the file gives fit points: the caller draws those, as before.
    let spans = n - p;
    let uniform = knots[..=p].iter().all(|k| *k == lo)
        && knots[n..].iter().all(|k| *k == hi)
        && (0..=spans).all(|i| (knots[p + i] - (lo + (hi - lo) * i as f64 / spans as f64)).abs() <= 1e-9 * (hi - lo));
    if uniform && !rational && (n <= cap || !split_long || !no_fit) {
        return None;
    }
    visit(work, knots.len() + n).ok()?;
    let ctrl_h: Vec<HPoint> = ctrl
        .iter()
        .enumerate()
        .map(|(i, q)| HPoint::weighted(Vec3::new(q.x, q.y, 0.0), if rational { weights.get(i).copied().unwrap_or(1.0) } else { 1.0 }))
        .collect();
    // Break points: the domain's ends, every interior knot repeated more than the degree, and
    // where a piece would pass the cap (#10875). A piece between two cuts has p + 1 control
    // points plus one per knot strictly inside it, so it is cut at the knot that would take it over.
    let inside_max = if split_long { cap.checked_sub(p + 1).filter(|m| *m > 0)? } else { usize::MAX };
    let mut cuts = vec![lo];
    let (mut i, mut inside) = (p + 1, 0usize);
    while i < n {
        let run = knots[i..].iter().take_while(|k| **k == knots[i]).count();
        if knots[i] > lo && knots[i] < hi {
            if run > p || inside + run > inside_max {
                cuts.push(knots[i]);
                inside = 0;
            } else {
                inside += run;
            }
        }
        i += run;
    }
    cuts.push(hi);
    let mut pieces = Vec::new();
    for w in cuts.windows(2) {
        let (k, c) = bspline::segment(p, knots, &ctrl_h, w[0], w[1]).ok()?;
        visit(work, c.len()).ok()?;
        let mut pts = Vec::with_capacity(c.len());
        let mut ws = Vec::with_capacity(c.len());
        for h in &c {
            let q = h.project()?;
            pts.push(Vec2::new(q.x, q.y));
            ws.push(h.w);
        }
        if !pts.iter().all(|q| q.is_finite()) {
            return None;
        }
        pieces.push(Geom2::Nurbs { pts, degree: p as u8, knots: k, weights: if rational { ws } else { Vec::new() } });
    }
    Some(pieces)
}

pub(super) fn copy_points(points: &[Vec2], work: &mut usize) -> Result<Vec<Vec2>> {
    visit(work, points.len())?;
    let mut copied = Vec::new();
    copied.try_reserve_exact(points.len()).map_err(|_| IoError::Invalid("DXF sketch point copy allocation failed".into()))?;
    copied.extend_from_slice(points);
    Ok(copied)
}
pub(super) fn copy_text(text: &str, work: &mut usize) -> Result<String> {
    visit(work, text.len())?;
    let mut copied = String::new();
    copied.try_reserve_exact(text.len()).map_err(|_| IoError::Invalid("DXF sketch text copy allocation failed".into()))?;
    copied.push_str(text);
    Ok(copied)
}
/// MTEXT's formatting codes (`{\fArial;Hi}`) are read as the text they format, not put into
/// the sketch text literally.
fn legacy_text(text: &str, mtext: bool, work: &mut usize) -> Result<String> {
    visit(work, text.len())?;
    if mtext && let Some(decoded) = super::text_value::mtext_or_raw(text) {
        return Ok(decoded);
    }
    paragraph_text(text)
}
fn paragraph_text(text: &str) -> Result<String> {
    let mut copied = String::new();
    copied.try_reserve_exact(text.len()).map_err(|_| IoError::Invalid("DXF sketch text allocation failed".into()))?;
    for (index, part) in text.split("\\P").enumerate() {
        if index > 0 {
            copied.push('\n');
        }
        copied.push_str(part);
    }
    Ok(copied)
}

#[cfg(test)]
mod text_angle_tests {
    use super::*;

    /// #30843: MTEXT's group 50 is radians, TEXT's is degrees.
    #[test]
    fn an_mtext_rotation_is_in_radians() {
        let entity = |kind: &str, angle: f64| Ent { kind: kind.into(), f: vec![(50, angle)], s: Vec::new() };
        assert!((text_angle_deg(&entity("MTEXT", std::f64::consts::FRAC_PI_2)) - 90.0).abs() < 1e-9);
        assert_eq!(text_angle_deg(&entity("TEXT", 90.0)), 90.0);
    }
}

#[cfg(test)]
mod stretched_arc_tests {
    use super::*;

    const LAST: usize = STRETCHED_PIECES as usize;

    /// An ARC of radius 1 about 0 in an INSERT of scales `x` and 1.
    fn arc(degrees: [f64; 2], x: f64, reversed: bool) -> ArcPlace {
        ArcPlace { centre: Vec2::ZERO, inserts: Affine::insert(Vec2::ZERO, Vec2::ZERO, x, 1.0, 0.0), radius: 1.0, reversed, degrees }
    }

    fn points(arc: &ArcPlace) -> Vec<Vec2> {
        match arc.stretched() {
            Ok((Geom2::Spline { pts, .. }, false)) if pts.len() == LAST + 1 => pts,
            other => panic!("{:?}: {other:?}", arc.degrees),
        }
    }

    /// 2^60 degrees is 136 and some whole turns, and an f64's step there is 256 degrees: the arc to 226 has the
    /// points of the one from 136, to the last digit, and so has any other a whole number of turns away.
    #[test]
    fn a_stretched_arc_is_the_same_whole_turns_on() {
        let near = [136.0, 226.0];
        let turns = |n: i32| 360.0 * f64::from(n);
        for far in [[(1u64 << 60) as f64, 226.0], [136.0, 226.0 - 360.0], [136.0 + turns(1 << 20), 226.0 - turns(1 << 22)], [136.0 - turns(3), 226.0]]
        {
            for (x, reversed) in [(2.0, false), (-2.0, false), (2.0, true), (-2.0, true)] {
                let (arc, plain) = (arc(far, x, reversed), arc(near, x, reversed));
                assert_eq!(points(&arc), points(&plain), "{far:?}, {x}, {reversed}");
                assert_eq!(arc.gap_radius(), plain.gap_radius(), "{far:?}, {x}, {reversed}");
            }
        }
        let plain = points(&arc(near, 2.0, false));
        for (i, p) in plain.iter().enumerate() {
            let (sin, cos) = (136.0 + 90.0 * i as f64 / LAST as f64).to_radians().det_sin_cos();
            assert!((*p - Vec2::new(2.0 * cos, sin)).len() < 1e-14, "{i}: {p:?}");
        }
        // The gap's middle is at 1 degree, and runs square to it.
        let (sin, cos) = 1f64.to_radians().det_sin_cos();
        assert!((arc(near, 2.0, false).gap_radius() - Vec2::new(-2.0 * sin, cos).len()).abs() < 1e-15);
        // Mirrored by the INSERT it runs on in its own order; with its Z axis down it is turned about.
        let mirrored: Vec<Vec2> = plain.iter().map(|p| Vec2::new(-p.x, p.y)).collect();
        assert_eq!(points(&arc(near, -2.0, false)), mirrored);
        assert_eq!(points(&arc(near, 2.0, true)), mirrored.into_iter().rev().collect::<Vec<_>>());
    }

    /// An arc that leaves less than an f64's step at 360 degrees out of its turn goes all the way round,
    /// and its ends stay as near each other as they are written.
    #[test]
    fn a_stretched_arc_a_hair_short_of_its_turn_goes_round() {
        for degrees in [[-5e-14, 359.999_999_999_999_94], [1e-14, 360.0], [1e-14, 720.0]] {
            for (x, reversed) in [(2.0, false), (-2.0, false), (2.0, true)] {
                let pts = points(&arc(degrees, x, reversed));
                let side = if reversed { -x } else { x };
                assert!((pts[LAST / 2] - Vec2::new(-side, 0.0)).len() < 1e-14, "{degrees:?}, {x}: {:?}", pts[LAST / 2]);
                let quarters = [pts[LAST / 4], pts[3 * LAST / 4]].map(|p| p.y);
                let up = if reversed { -1.0 } else { 1.0 };
                assert!((quarters[0] - up).abs() < 1e-14 && (quarters[1] + up).abs() < 1e-14, "{degrees:?}, {x}: {quarters:?}");
                assert!((pts[0] - pts[LAST]).len() < 1e-14, "{degrees:?}, {x}");
            }
        }
    }

    /// The same from a file. A flat import reads no angle of 1e12 or more: this one is 7.7e11.
    #[test]
    fn a_file_with_an_angle_many_turns_on_draws_its_stretched_arc() {
        let from = 136.0 + 360.0 * f64::from(i32::MAX);
        let text = format!(
            "0~SECTION~2~BLOCKS~0~BLOCK~2~B~10~0~20~0~0~ARC~10~0~20~0~40~1~50~{from}~51~226~0~ENDBLK~0~ENDSEC~0~SECTION~2~ENTITIES~\
             0~INSERT~2~B~10~0~20~0~41~2~42~1~0~ENDSEC~0~EOF~"
        );
        let read = read_dxf_file_with_profile(&text.replace('~', "\n"), DxfReadProfile::SketchImport).unwrap();
        let geometry = read.sketch_geometry().unwrap();
        let [Geom2::Spline { pts, .. }] = geometry.as_slice() else { panic!("{geometry:?}") };
        assert_eq!(pts, &points(&arc([136.0, 226.0], 2.0, false)));
    }
}
