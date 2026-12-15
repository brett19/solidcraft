//! A record of every scx call SolidCraft makes, for scx's own test corpus (scx PF4309: the
//! `sc-calls` cases of scx-difftest's `t_sc_calls`, replayed by scx-rig's `calls`).
//!
//! Off unless `SOLIDCRAFT_SCX_CAPTURE_DIR` names a directory; off, each hooked call costs one
//! load of a `OnceLock` and nothing is built. On, each hooked call writes one JSON line to
//! `<dir>/calls/<pid>.jsonl`:
//!
//! - `op` (scx's own name for the call: `boolean`, `blend_with`, `check`, ...), `site` (the
//!   SolidCraft file and line), `test` (the test the process runs, from libtest's arguments,
//!   else the thread's name) and `thread`;
//! - `operands`: each a role and the content hash (sha256) of the operand's file, written once
//!   to `<dir>/bodies/<hash>.scxb` (scx-record's binary body record) or `<dir>/step/<hash>.step`;
//!   a body with no record (`WriteCause::NoRecord`) is noted with the cause and, where scx
//!   writes it, its STEP;
//! - `options` (the call's arguments as values a replay rebuilds) and `options_debug` (their
//!   `Debug`, which a replay compares its rebuilt arguments against), `replay` (false where the
//!   arguments are not all written as values: the call is noted for counts only);
//! - `settings` (proofs, budget, seed) and `resolution` (the document's, mm);
//! - `outcome`: `ok`, and for Ok the result body's counts, resolution, volume and area (where
//!   the call makes a body); for Err the error's kind and name and its one-line text;
//! - `wall_ms`, the call's own time.
//!
//! Past `<dir>/FULL` (made by whoever watches the capture's size) no new operand file is
//! written; the call is recorded with `"dropped": "full"` on that operand.
//!
//! Capturing never changes a calculation: nothing here returns an error to the caller or
//! panics out of it (each record is built under `catch_unwind`), and a write that fails drops
//! the record.

use std::fmt::Debug;
use std::fs::{File, OpenOptions};
use std::io::Write as _;
use std::panic::{AssertUnwindSafe, Location, catch_unwind};
use std::path::{Path, PathBuf};
use std::sync::{Mutex, OnceLock};
use std::time::Instant;

use serde_json::{Map, Value, json};
use sha2::{Digest, Sha256};

/// The environment variable naming the capture directory.
pub const CAPTURE_DIR: &str = "SOLIDCRAFT_SCX_CAPTURE_DIR";

struct Sink {
    root: PathBuf,
    lines: Mutex<Option<File>>,
    test: Option<String>,
    binary: String,
}

static SINK: OnceLock<Option<Sink>> = OnceLock::new();

fn sink() -> Option<&'static Sink> {
    SINK.get_or_init(|| {
        let root = PathBuf::from(std::env::var_os(CAPTURE_DIR)?);
        for d in ["calls", "bodies", "step"] {
            std::fs::create_dir_all(root.join(d)).ok()?;
        }
        let file = OpenOptions::new().create(true).append(true).open(root.join("calls").join(format!("{}.jsonl", std::process::id()))).ok()?;
        let args: Vec<String> = std::env::args().collect();
        // libtest under nextest: `<binary> --exact <test> --nocapture`.
        // (`--ignored` may come between.)
        let test = args.iter().position(|a| a == "--exact").and_then(|i| args.iter().skip(i + 1).find(|a| !a.starts_with("--"))).cloned();
        let binary = args
            .first()
            .and_then(|a| Path::new(a).file_name())
            .map(|n| {
                let n = n.to_string_lossy();
                // cargo's test binaries end in `-<16 hex digits>`.
                match n.rsplit_once('-') {
                    Some((stem, hash)) if hash.len() == 16 && hash.bytes().all(|b| b.is_ascii_hexdigit()) => stem.to_owned(),
                    _ => n.into_owned(),
                }
            })
            .unwrap_or_default();
        Some(Sink { root, lines: Mutex::new(Some(file)), test, binary })
    })
    .as_ref()
}

/// Whether calls are captured.
pub fn on() -> bool {
    sink().is_some()
}

/// One call's record, built before the call and finished after it.
pub struct Rec {
    op: &'static str,
    site: &'static Location<'static>,
    operands: Vec<Value>,
    options: Map<String, Value>,
    debug: Vec<String>,
    replay: bool,
    settings: Value,
    resolution: Option<f64>,
    notes: Vec<String>,
}

/// A record of the call `op`, or `None` when capture is off.
#[track_caller]
pub fn begin(op: &'static str) -> Option<Rec> {
    sink()?;
    Some(Rec {
        op,
        site: Location::caller(),
        operands: Vec::new(),
        options: Map::new(),
        debug: Vec::new(),
        replay: true,
        settings: Value::Null,
        resolution: None,
        notes: Vec::new(),
    })
}

fn sha256_hex(bytes: &[u8]) -> String {
    let d = Sha256::digest(bytes);
    let mut s = String::with_capacity(64);
    for b in d {
        s.push_str(&format!("{b:02x}"));
    }
    s
}

/// Writes `bytes` once under `dir/<hash>.<ext>`; the hash, or why the file was not written.
fn put(dir: &str, ext: &str, bytes: &[u8]) -> Result<String, String> {
    let sink = sink().ok_or("capture off")?;
    let hash = sha256_hex(bytes);
    let path = sink.root.join(dir).join(format!("{hash}.{ext}"));
    if path.exists() {
        return Ok(hash);
    }
    if sink.root.join("FULL").exists() {
        return Err("full".into());
    }
    let tmp = sink.root.join(dir).join(format!(".{hash}.{}.tmp", std::process::id()));
    std::fs::write(&tmp, bytes).map_err(|e| e.to_string())?;
    std::fs::rename(&tmp, &path).map_err(|e| e.to_string())?;
    Ok(hash)
}

/// The fields a body's operand or outcome carries: counts and resolution.
fn counts(b: &scx_brep::Brep) -> Map<String, Value> {
    let mut m = Map::new();
    m.insert("faces".into(), json!(b.faces().count()));
    m.insert("edges".into(), json!(b.edges().count()));
    m.insert("vertices".into(), json!(b.vertices().count()));
    m.insert("resolution".into(), json!(b.resolution().zone().mm()));
    m
}

/// The body's volume and area by scx_mass (relative accuracy 1e-6, its own budget), or why not.
fn measure(b: &scx_brep::Brep, m: &mut Map<String, Value>) {
    let got = (|| {
        let spec = scx_mass::MassSpec::new(scx_mass::RelAccuracy::new(1e-6).map_err(|e| format!("{e:?}"))?);
        let mut budget = scx_num::budget::Budget::new(1 << 26);
        let stop = scx_num::budget::Stop::new();
        let mut scratch = scx_brep::op::Scratch::new();
        scx_mass::mass(b, &spec, &mut scratch, &mut budget, &stop).map_err(|e| e.name().to_owned())
    })();
    match got {
        Ok(mass) => {
            m.insert("volume".into(), num(mass.volume));
            m.insert("area".into(), num(mass.area));
        }
        Err(e) => {
            m.insert("mass".into(), json!(e));
        }
    }
}

fn num(x: f64) -> Value {
    serde_json::Number::from_f64(x).map_or(Value::Null, Value::Number)
}

impl Rec {
    /// The body operand `role`.
    pub fn body(&mut self, role: &str, b: &scx_brep::Brep) {
        let mut v = counts(b);
        v.insert("role".into(), json!(role));
        match scx_record::encode(b) {
            Ok(bytes) => {
                v.insert("bytes".into(), json!(bytes.len()));
                match put("bodies", "scxb", &bytes) {
                    Ok(h) => {
                        v.insert("body".into(), json!(h));
                    }
                    Err(e) => {
                        v.insert("dropped".into(), json!(e));
                        self.replay = false;
                    }
                }
            }
            Err(e) => {
                v.insert("unrecorded".into(), json!(format!("{:?}", e.cause)));
                self.replay = false;
                // Kept as STEP where scx writes it.
                let step = crate::scx::with_cx(|cx| {
                    let bodies = [scx_step::write::Body::new(role, b)];
                    scx_step::write::write_bodies(&format!("{role}.step"), &bodies, &scx_step::write::WriteOptions::default(), cx)
                        .map(|w| w.into_parts().0.text)
                });
                if let Ok(text) = step
                    && let Ok(h) = put("step", "step", text.as_bytes())
                {
                    v.insert("step".into(), json!(h));
                }
            }
        }
        self.operands.push(Value::Object(v));
    }

    /// The STEP text operand `role`.
    pub fn step_text(&mut self, role: &str, text: &str) {
        let mut v = Map::new();
        v.insert("role".into(), json!(role));
        v.insert("bytes".into(), json!(text.len()));
        match put("step", "step", text.as_bytes()) {
            Ok(h) => {
                v.insert("step".into(), json!(h));
            }
            Err(e) => {
                v.insert("dropped".into(), json!(e));
                self.replay = false;
            }
        }
        self.operands.push(Value::Object(v));
    }

    /// The argument `key` as a value a replay rebuilds.
    pub fn opt(&mut self, key: &str, v: Value) {
        self.options.insert(key.into(), v);
    }

    /// The `Debug` of an argument, compared by a replay with its rebuilt argument's.
    pub fn debug(&mut self, key: &str, d: &dyn Debug) {
        self.debug.push(format!("{key}: {d:?}"));
    }

    /// The call cannot be replayed from the record (`why`): it is kept for counts only.
    pub fn no_replay(&mut self, why: &str) {
        self.replay = false;
        self.notes.push(why.to_owned());
    }

    /// The settings and document of `cx`.
    pub fn cx(&mut self, cx: &scx_brep::op::Cx<'_>) {
        self.settings(cx.settings.proofs, cx.settings.budget, cx.settings.seed);
        self.resolution = Some(cx.doc.resolution().zone().mm());
    }

    /// The settings of a call that takes a budget and proofs directly.
    pub fn settings(&mut self, proofs: scx_num::cert::Proofs, budget: u64, seed: u64) {
        self.settings = json!({ "proofs": format!("{proofs:?}"), "budget": budget, "seed": seed });
    }

    fn line(self, outcome: Value, wall_ms: f64) -> Option<String> {
        let sink = sink()?;
        let thread = std::thread::current().name().map(str::to_owned);
        let test = sink.test.clone().or_else(|| thread.clone());
        let site = format!("{}:{}", self.site.file(), self.site.line());
        let v = json!({
            "v": 1,
            "op": self.op,
            "site": site,
            "binary": sink.binary,
            "test": test,
            "thread": thread,
            "operands": self.operands,
            "options": self.options,
            "options_debug": self.debug,
            "replay": self.replay,
            "notes": self.notes,
            "settings": self.settings,
            "resolution": self.resolution,
            "outcome": outcome,
            "wall_ms": wall_ms,
        });
        serde_json::to_string(&v).ok()
    }
}

/// What a call answered, for its record.
pub trait Answer {
    /// The result's body, where the call makes one.
    fn body(&self) -> Option<&scx_brep::Brep> {
        None
    }
    /// Anything else the answer says, as fields of the outcome.
    fn fields(&self, _m: &mut Map<String, Value>) {}
}

/// An scx error's kind and stable name.
pub trait Kinded {
    /// The kind (`refused`, `unsupported`, ...).
    fn kind_word(&self) -> &'static str;
    /// The error's stable name.
    fn name_word(&self) -> String;
    /// The one-line text, at most 400 characters.
    fn text_line(&self) -> String;
}

macro_rules! kinded {
    ($($t:ty),* $(,)?) => {$(
        impl Kinded for $t {
            fn kind_word(&self) -> &'static str {
                self.kind().name()
            }
            fn name_word(&self) -> String {
                self.name().to_owned()
            }
            fn text_line(&self) -> String {
                self.to_string().chars().take(400).collect()
            }
        }
    )*};
}

macro_rules! kinded_debug {
    ($($t:ty),* $(,)?) => {$(
        impl Kinded for $t {
            fn kind_word(&self) -> &'static str {
                self.kind().name()
            }
            fn name_word(&self) -> String {
                debug_name(self)
            }
            fn text_line(&self) -> String {
                format!("{self:?}").chars().take(400).collect()
            }
        }
    )*};
}

kinded!(
    scx_boolean::BooleanError,
    scx_blend::InsertError,
    scx_check::CheckError,
    scx_mass::MassError,
    scx_tess::TessError,
    scx_repair::RepairError,
    scx_step::StepError,
);
kinded_debug!(scx_blend::OpenError, scx_offset::OffsetError, scx_local::LocalError);

/// A name read from an error's `Debug`: its variants down the nesting, skipping field names
/// and ids (`Geom/PastSideEdge`).
fn debug_name(e: &dyn Debug) -> String {
    let text = format!("{e:?}");
    let mut parts: Vec<&str> = Vec::new();
    for tok in text.split(|c: char| !(c.is_ascii_alphanumeric() || c == '_')) {
        let Some(first) = tok.chars().next() else { continue };
        if first.is_ascii_uppercase() && !tok.ends_with("Id") && !matches!(tok, "Some" | "None" | "Length" | "Point3" | "Vec3") {
            parts.push(tok);
        }
        if parts.len() == 3 {
            break;
        }
    }
    parts.join("/")
}

/// Runs `f`, the scx call `rec` describes, and writes the record with its answer.
pub fn run<T: Answer, E: Kinded>(rec: Option<Rec>, f: impl FnOnce() -> Result<T, E>) -> Result<T, E> {
    let Some(rec) = rec else { return f() };
    let t = Instant::now();
    let out = f();
    let wall_ms = t.elapsed().as_secs_f64() * 1e3;
    let _ = catch_unwind(AssertUnwindSafe(|| {
        let outcome = match &out {
            Ok(v) => {
                let mut m = Map::new();
                m.insert("ok".into(), json!(true));
                if let Some(b) = v.body() {
                    m.extend(counts(b));
                    measure(b, &mut m);
                }
                v.fields(&mut m);
                Value::Object(m)
            }
            Err(e) => {
                json!({ "ok": false, "kind": e.kind_word(), "name": e.name_word(), "text": e.text_line() })
            }
        };
        write_line(rec, outcome, wall_ms);
    }));
    out
}

fn write_line(rec: Rec, outcome: Value, wall_ms: f64) {
    let Some(line) = rec.line(outcome, wall_ms) else { return };
    let Some(sink) = sink() else { return };
    if let Ok(mut g) = sink.lines.lock()
        && let Some(f) = g.as_mut()
    {
        let mut bytes = line.into_bytes();
        bytes.push(b'\n');
        // One write per line, so lines of threads never interleave.
        if f.write_all(&bytes).is_err() {
            *g = None;
        }
    }
}

/// Builds the record with `fill` when capture is on (inside `catch_unwind`: a record that
/// cannot be built is dropped, the call runs all the same).
#[track_caller]
pub fn record(op: &'static str, fill: impl FnOnce(&mut Rec)) -> Option<Rec> {
    let mut rec = begin(op)?;
    catch_unwind(AssertUnwindSafe(move || {
        fill(&mut rec);
        rec
    }))
    .ok()
}

// ---- answers ------------------------------------------------------------------------------

impl<X> Answer for scx_brep::op::Done<X> {
    fn body(&self) -> Option<&scx_brep::Brep> {
        Some(&self.body)
    }
    fn fields(&self, m: &mut Map<String, Value>) {
        if !self.report.warnings.is_empty() {
            m.insert("warnings".into(), json!(self.report.warnings.len()));
        }
    }
}

impl Answer for scx_blend::Blended {
    fn body(&self) -> Option<&scx_brep::Brep> {
        Some(&self.done.body)
    }
    fn fields(&self, m: &mut Map<String, Value>) {
        if !self.done.report.warnings.is_empty() {
            m.insert("warnings".into(), json!(self.done.report.warnings.len()));
        }
        m.insert("fills".into(), json!(self.fills.len()));
    }
}

impl Answer for scx_blend::OpenBlended {
    fn body(&self) -> Option<&scx_brep::Brep> {
        Some(&self.done.body)
    }
}

impl Answer for scx_local::Removal {
    fn body(&self) -> Option<&scx_brep::Brep> {
        Some(&self.done.body)
    }
}

impl Answer for scx_check::Findings {
    fn fields(&self, m: &mut Map<String, Value>) {
        let mut kinds: Vec<String> = self.list.iter().map(|f| debug_name(f).split('/').next().unwrap_or("").to_owned()).collect();
        kinds.sort();
        kinds.dedup();
        m.insert("findings".into(), json!(self.list.len()));
        m.insert("finding_kinds".into(), json!(kinds));
        m.insert("undecided".into(), json!(self.undecided.len()));
        m.insert("unchecked".into(), json!(self.unchecked.len()));
    }
}

impl Answer for scx_mass::Mass {
    fn fields(&self, m: &mut Map<String, Value>) {
        m.insert("volume".into(), num(self.volume));
        m.insert("area".into(), num(self.area));
    }
}

impl Answer for scx_tess::Mesh {}

impl Answer for (scx_tess::Mesh, scx_tess::PlanStats) {}

// A mesh call records only that it answered: its mesh is no model decision (xtask mesh-decisions).
impl Answer for (scx_tess::TessPlan, scx_tess::PlanStats) {}

impl Answer for scx_step::Import {
    fn fields(&self, m: &mut Map<String, Value>) {
        m.insert("built".into(), json!(self.built.len()));
        m.insert("unbuilt".into(), json!(self.unbuilt.len()));
        let mut faces = 0usize;
        for b in &self.built {
            faces += b.body.faces().count();
        }
        m.insert("faces".into(), json!(faces));
    }
}

impl Answer for scx_boolean::Sides {
    fn body(&self) -> Option<&scx_brep::Brep> {
        Some(&self.done.body)
    }
}

/// An answer that is the body itself (an edit's finish).
pub struct Made<'a>(pub &'a scx_brep::Brep);

impl Answer for Made<'_> {
    fn body(&self) -> Option<&scx_brep::Brep> {
        Some(self.0)
    }
}

// ---- argument values ----------------------------------------------------------------------

/// A face, edge or vertex id as its slot.
pub fn ids<I: Copy>(xs: &[I], raw: impl Fn(I) -> u32) -> Value {
    json!(xs.iter().map(|&x| raw(x)).collect::<Vec<_>>())
}

/// A point or vector as three numbers.
pub fn xyz(x: f64, y: f64, z: f64) -> Value {
    json!([num(x), num(y), num(z)])
}

/// A blend's size as a value, or `None` where it has none (a law).
pub fn blend_size(s: &scx_blend::Size) -> Option<Value> {
    use scx_blend::{Chamfer, Size};
    Some(match s {
        Size::Radius(r) => json!({ "radius": num(r.mm()) }),
        Size::ChordWidth(w) => json!({ "chord_width": num(w.mm()) }),
        Size::Chamfer(Chamfer::Equal(d)) => json!({ "chamfer": num(d.mm()) }),
        Size::Chamfer(Chamfer::Distances { first, second, along }) => {
            json!({ "chamfer_distances": [num(first.mm()), num(second.mm())], "along": along.raw() })
        }
        _ => return None,
    })
}

/// A blend's section as a value, or `None` (a smooth section).
pub fn blend_section(s: &scx_surface::blend::Section) -> Option<Value> {
    use scx_surface::blend::Section;
    Some(match s {
        Section::Chord => json!("chord"),
        Section::Circle => json!("circle"),
        Section::Conic(rho) => json!({ "conic": num(rho.get()) }),
        _ => return None,
    })
}

/// `scx_blend::blend_with`'s asks and options on `rec`.
pub fn blend_args(rec: &mut Rec, asks: &[scx_blend::BlendAsk], opts: &scx_blend::BlendOptions) {
    let mut out = Vec::new();
    for a in asks {
        let (Some(size), Some(section)) = (blend_size(&a.size), blend_section(&a.section)) else {
            rec.no_replay("a blend ask's size is a law or its section smooth");
            return;
        };
        out.push(json!({ "edges": ids(&a.edges, scx_brep::EdgeId::raw), "size": size, "section": section }));
    }
    rec.opt("asks", Value::Array(out));
    let fit = match opts.fit {
        scx_surface::blend::NetFit::Exact => json!("exact"),
        scx_surface::blend::NetFit::Reduce { bound } => json!({ "reduce": num(bound) }),
        scx_surface::blend::NetFit::Taper { bound } => json!({ "taper": num(bound) }),
        _ => {
            rec.no_replay("a net fit not written");
            Value::Null
        }
    };
    let setbacks: Vec<Value> = opts
        .setbacks
        .iter()
        .map(|s| json!({ "edge": s.edge.raw(), "vertex": s.vertex.map(scx_brep::VertexId::raw), "distance": num(s.distance.mm()) }))
        .collect();
    let turns: Vec<Value> = opts
        .edge_turns
        .iter()
        .map(|t| json!({ "edge": t.edge.raw(), "turn": format!("{:?}", t.turn), "group": t.group, "vertex": t.vertex.map(scx_brep::VertexId::raw) }))
        .collect();
    rec.opt(
        "opts",
        json!({
            "setbacks": setbacks,
            "fit": fit,
            "chamfer_corner": format!("{:?}", opts.chamfer_corner),
            "turn": format!("{:?}", opts.turn),
            "edge_turns": turns,
            "order2_fill": format!("{:?}", opts.order2_fill),
            "taken_whole": format!("{:?}", opts.taken_whole),
            "edge_overflow": format!("{:?}", opts.edge_overflow),
        }),
    );
    rec.debug("asks", &asks);
    rec.debug("opts", opts);
}

/// A tessellation spec as a value (`None` where it has a size field, which is a closure).
pub fn tess_spec(rec: &mut Rec, spec: &scx_tess::TessSpec) {
    if spec.size_field().is_some() {
        rec.no_replay("the tessellation spec has a size field");
    }
    rec.opt(
        "spec",
        json!({
            "chord": num(spec.chord().mm()),
            "resolution": num(spec.resolution().zone().mm()),
            "angle": spec.angle().map(num),
            "angle_floor": spec.angle_floor().map(|l| num(l.mm())),
            "edge_length": spec.edge_length().map(|l| num(l.mm())),
            "min_angle": spec.min_angle().map(num),
        }),
    );
    rec.debug("spec", spec);
}

// ---- the hooked calls ---------------------------------------------------------------------
//
// Each is the scx call of the same name, recorded when capture is on. A call site uses these
// in place of scx's own, so its file and line are the record's `site`.

use scx_brep::op::Cx;
use scx_brep::{Brep, FaceId};
use scx_num::units::Length;

fn faces(xs: &[FaceId]) -> Value {
    ids(xs, FaceId::raw)
}

/// `scx_blend::blend_with`, recorded.
#[track_caller]
pub fn blend_with(
    body: &Brep,
    asks: &[scx_blend::BlendAsk],
    opts: &scx_blend::BlendOptions,
    cx: &mut Cx<'_>,
) -> Result<scx_blend::Blended, scx_blend::InsertError> {
    let rec = record("blend_with", |r| {
        r.cx(cx);
        r.body("body", body);
        blend_args(r, asks, opts);
    });
    run(rec, || scx_blend::blend_with(body, asks, opts, cx))
}

/// `scx_blend::blend_open`, recorded.
#[track_caller]
pub fn blend_open(
    body: &Brep,
    asks: &[scx_blend::BlendAsk],
    opts: &scx_blend::BlendOptions,
    cx: &mut Cx<'_>,
) -> Result<scx_blend::OpenBlended, scx_blend::OpenError> {
    let rec = record("blend_open", |r| {
        r.cx(cx);
        r.body("body", body);
        blend_args(r, asks, opts);
    });
    run(rec, || scx_blend::blend_open(body, asks, opts, cx))
}

fn join_word(j: scx_offset::Join) -> Value {
    json!(format!("{j:?}"))
}

/// `scx_offset::shell`, recorded.
#[track_caller]
pub fn shell(
    body: &Brep,
    open: &[FaceId],
    by: Length,
    join: scx_offset::Join,
    cx: &mut Cx<'_>,
) -> Result<scx_brep::op::Done<scx_offset::Shelled>, scx_offset::OffsetError> {
    let rec = record("shell", |r| {
        r.cx(cx);
        r.body("body", body);
        r.opt("open", faces(open));
        r.opt("thickness", num(by.mm()));
        r.opt("join", join_word(join));
    });
    run(rec, || scx_offset::shell(body, open, by, join, cx))
}

/// `scx_offset::thicken`, recorded.
#[track_caller]
pub fn thicken(
    body: &Brep,
    how: scx_offset::Thicken,
    join: scx_offset::Join,
    cx: &mut Cx<'_>,
) -> Result<scx_brep::op::Done<scx_offset::Thickened>, scx_offset::OffsetError> {
    let rec = record("thicken", |r| {
        r.cx(cx);
        r.body("body", body);
        let v = match how {
            scx_offset::Thicken::Out(l) => json!({ "out": num(l.mm()) }),
            scx_offset::Thicken::In(l) => json!({ "in": num(l.mm()) }),
            scx_offset::Thicken::Toward { point, thickness } => json!({ "toward": xyz(point.x, point.y, point.z), "thickness": num(thickness.mm()) }),
            scx_offset::Thicken::Both { out, inside } => json!({ "both": [num(out.mm()), num(inside.mm())] }),
        };
        r.opt("how", v);
        r.opt("join", join_word(join));
        r.debug("how", &how);
    });
    run(rec, || scx_offset::thicken(body, how, join, cx))
}

/// `scx_offset::offset_faces`, recorded.
#[track_caller]
pub fn offset_faces(
    body: &Brep,
    asks: &[(FaceId, Length)],
    join: scx_offset::Join,
    cx: &mut Cx<'_>,
) -> Result<scx_brep::op::Done<scx_offset::Offset>, scx_offset::OffsetError> {
    let rec = record("offset_faces", |r| {
        r.cx(cx);
        r.body("body", body);
        r.opt("asks", json!(asks.iter().map(|(f, l)| json!([f.raw(), num(l.mm())])).collect::<Vec<_>>()));
        r.opt("join", join_word(join));
    });
    run(rec, || scx_offset::offset_faces(body, asks, join, cx))
}

/// `scx_local::move_faces`, recorded.
#[track_caller]
pub fn move_faces(
    body: &Brep,
    fs: &[FaceId],
    by: scx_local::Motion,
    cx: &mut Cx<'_>,
) -> Result<scx_brep::op::Done<scx_local::Moved>, scx_local::LocalError> {
    let rec = record("move_faces", |r| {
        r.cx(cx);
        r.body("body", body);
        r.opt("faces", faces(fs));
        let v = match by {
            scx_local::Motion::Translate(v) => json!({ "translate": xyz(v.x, v.y, v.z) }),
            scx_local::Motion::Rotate { point, axis, angle } => {
                let a = axis.as_vec();
                json!({ "rotate": { "point": xyz(point.x, point.y, point.z), "axis": xyz(a.x, a.y, a.z), "angle": num(angle) } })
            }
            scx_local::Motion::TurnThenShift { point, axis, angle, shift } => {
                let a = axis.as_vec();
                json!({ "turn_then_shift": { "point": xyz(point.x, point.y, point.z), "axis": xyz(a.x, a.y, a.z), "angle": num(angle), "shift": xyz(shift.x, shift.y, shift.z) } })
            }
            scx_local::Motion::Offset(l) => json!({ "offset": num(l.mm()) }),
        };
        r.opt("motion", v);
        r.debug("motion", &by);
    });
    run(rec, || scx_local::move_faces(body, fs, by, cx))
}

/// `scx_local::remove_faces`, recorded.
#[track_caller]
pub fn remove_faces(body: &Brep, fs: &[FaceId], cx: &mut Cx<'_>) -> Result<scx_local::Removal, scx_local::LocalError> {
    let rec = record("remove_faces", |r| {
        r.cx(cx);
        r.body("body", body);
        r.opt("faces", faces(fs));
    });
    run(rec, || scx_local::remove_faces(body, fs, cx))
}

/// `scx_check::check`, recorded.
#[track_caller]
pub fn check(body: &Brep, cx: &mut Cx<'_>, scope: scx_check::Scope) -> Result<scx_check::Findings, scx_check::CheckError> {
    let rec = record("check", |r| {
        r.cx(cx);
        r.body("body", body);
        r.opt("scope", json!(format!("{scope:?}")));
    });
    run(rec, || scx_check::check(body, cx, scope))
}

/// `scx_check::check_edit`, recorded.
#[track_caller]
pub fn check_edit(body: &Brep, base: &Brep, cx: &mut Cx<'_>, scope: scx_check::Scope) -> Result<scx_check::Findings, scx_check::CheckError> {
    let rec = record("check_edit", |r| {
        r.cx(cx);
        r.body("body", body);
        r.body("base", base);
        r.opt("scope", json!(format!("{scope:?}")));
    });
    run(rec, || scx_check::check_edit(body, base, cx, scope))
}

/// `scx_mass::mass`, recorded.
#[track_caller]
pub fn mass(
    body: &Brep,
    spec: &scx_mass::MassSpec,
    scratch: &mut scx_brep::op::Scratch,
    budget: &mut scx_num::budget::Budget,
    stop: &scx_num::budget::Stop,
) -> Result<scx_mass::Mass, scx_mass::MassError> {
    let rec = record("mass", |r| {
        r.settings(scx_num::cert::Proofs::Prove, budget.remaining(), 0);
        r.body("body", body);
        r.opt("accuracy", num(spec.accuracy.get()));
        r.opt("density", num(spec.density));
        r.opt("about", spec.about.map_or(Value::Null, |p| xyz(p.x, p.y, p.z)));
        r.debug("spec", spec);
    });
    run(rec, || scx_mass::mass(body, spec, scratch, budget, stop))
}

/// `scx_tess::display_plan`, recorded.
#[track_caller]
pub fn display_plan(
    body: &Brep,
    spec: &scx_tess::TessSpec,
    proofs: scx_num::cert::Proofs,
    budget: &mut scx_num::budget::Budget,
    stop: &scx_num::budget::Stop,
) -> Result<(scx_tess::TessPlan, scx_tess::PlanStats), scx_tess::TessError> {
    let rec = record("display_plan", |r| {
        r.settings(proofs, budget.remaining(), 0);
        r.body("body", body);
        tess_spec(r, spec);
    });
    run(rec, || scx_tess::display_plan(body, spec, proofs, budget, stop))
}

/// `scx_tess::plan`, recorded.
#[track_caller]
pub fn plan(
    body: &Brep,
    spec: &scx_tess::TessSpec,
    budget: &mut scx_num::budget::Budget,
    stop: &scx_num::budget::Stop,
) -> Result<(scx_tess::Mesh, scx_tess::PlanStats), scx_tess::TessError> {
    let rec = record("plan", |r| {
        r.settings(scx_num::cert::Proofs::Prove, budget.remaining(), 0);
        r.body("body", body);
        tess_spec(r, spec);
    });
    run(rec, || scx_tess::plan(body, spec, budget, stop))
}

/// `scx_tess::tessellate`, recorded.
#[track_caller]
pub fn tessellate(
    body: &Brep,
    spec: &scx_tess::TessSpec,
    budget: &mut scx_num::budget::Budget,
    stop: &scx_num::budget::Stop,
) -> Result<scx_tess::Mesh, scx_tess::TessError> {
    let rec = record("tessellate", |r| {
        r.settings(scx_num::cert::Proofs::Prove, budget.remaining(), 0);
        r.body("body", body);
        tess_spec(r, spec);
    });
    run(rec, || scx_tess::tessellate(body, spec, budget, stop))
}

/// `scx_boolean::split`, recorded (a sheet tool replays; a surface tool is kept for counts).
#[track_caller]
pub fn split(body: &Brep, tool: &scx_boolean::Tool<'_>, cx: &mut Cx<'_>) -> Result<scx_boolean::Sides, scx_boolean::BooleanError> {
    let rec = record("split", |r| {
        r.cx(cx);
        r.body("body", body);
        match tool {
            scx_boolean::Tool::Sheet { sheet, facing } => {
                r.body("sheet", sheet);
                r.opt("facing", json!(facing.raw()));
            }
            scx_boolean::Tool::Surface(s) => {
                r.no_replay("a surface tool is not written");
                r.debug("surface", s);
            }
        }
    });
    run(rec, || scx_boolean::split(body, tool, cx))
}

/// `scx_step::import` of `text` (parsed as `ex`), recorded.
#[track_caller]
pub fn step_import(
    text: &str,
    ex: &scx_p21::Exchange,
    opts: &scx_step::ReadOptions,
    cx: &mut Cx<'_>,
) -> Result<scx_step::Import, scx_step::StepError> {
    let rec = step_record(text, opts, cx);
    run(rec, || scx_step::import(ex, opts, cx))
}

/// The record of a STEP import of `text` under `opts` (SolidCraft's own import builds the
/// bodies on worker threads, as `scx_step::import` does on one).
#[track_caller]
pub fn step_record(text: &str, opts: &scx_step::ReadOptions, cx: &scx_brep::op::Cx<'_>) -> Option<Rec> {
    record("step_import", |r| {
        r.cx(cx);
        r.step_text("text", text);
        r.opt(
            "opts",
            json!({
                "assume_units": opts.assume_units.map(|u| format!("{u:?}")),
                "close_gaps": opts.close_gaps,
                "heal": opts.heal,
                "surfaces_of_refused": opts.surfaces_of_refused,
                "proved_to": format!("{:?}", opts.proved_to),
            }),
        );
        r.debug("opts", opts);
    })
}

/// A record finished by hand: `rec`'s call ran for `wall_ms` and answered `answer`.
pub fn finish<T: Answer, E: Kinded>(rec: Option<Rec>, answer: Result<&T, &E>, wall_ms: f64) {
    let Some(rec) = rec else { return };
    let _ = catch_unwind(AssertUnwindSafe(|| {
        let outcome = match answer {
            Ok(v) => {
                let mut m = Map::new();
                m.insert("ok".into(), json!(true));
                if let Some(b) = v.body() {
                    m.extend(counts(b));
                    measure(b, &mut m);
                }
                v.fields(&mut m);
                Value::Object(m)
            }
            Err(e) => json!({ "ok": false, "kind": e.kind_word(), "name": e.name_word(), "text": e.text_line() }),
        };
        write_line(rec, outcome, wall_ms);
    }));
}

/// A rigid move of `body` by `a` (a draft's transform and finish), recorded as `transform`.
#[track_caller]
pub fn transform_record(body: &Brep, m: &[[f64; 4]; 4]) -> Option<Rec> {
    record("transform", |r| {
        r.body("body", body);
        r.opt("matrix", json!(m.iter().map(|row| row.iter().map(|&v| num(v)).collect::<Vec<_>>()).collect::<Vec<_>>()));
    })
}

/// An error read into its kind, name and text, for a call made of several scx steps.
#[derive(Debug)]
pub struct Failure {
    /// The kind's word.
    pub kind: &'static str,
    /// The stable name.
    pub name: String,
    /// The one-line text.
    pub text: String,
}

impl std::fmt::Display for Failure {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(&self.text)
    }
}

impl Kinded for Failure {
    fn kind_word(&self) -> &'static str {
        self.kind
    }
    fn name_word(&self) -> String {
        self.name.clone()
    }
    fn text_line(&self) -> String {
        self.text.chars().take(400).collect()
    }
}
