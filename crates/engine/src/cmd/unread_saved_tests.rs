//! Opening a design one of whose bodies was saved in a form this version cannot read.

use std::io::{Read as _, Write as _};
use std::path::{Path, PathBuf};

use serde_json::{Value, json};
use sha2::Digest as _;
use solidcraft_doc::unread_body::UnreadBody;

use super::super::Session;

const REBUILT: &str = "its saved shape could not be read, so what is shown is rebuilt and may differ from it";

fn volumes(s: &Session) -> Vec<(String, f64)> {
    s.model.state().bodies.iter().map(|b| (b.name.clone(), solidcraft_kernel::measure(&b.body).unwrap().volume.round())).collect()
}

/// A script's open of `path`: the session, and what the open warns of.
fn open(path: &Path) -> (Session, Vec<String>) {
    let mut s = Session::default();
    let said = open_in(&mut s, path);
    (s, said)
}

/// What opening `path` in `s` warns of, but for the kernel route of the made-up other version.
fn open_in(s: &mut Session, path: &Path) -> Vec<String> {
    let said = s.execute("doc.open", &json!({"path": path})).unwrap();
    let said = said["warnings"].as_array().into_iter().flatten().map(|w| w.as_str().unwrap().to_string());
    said.filter(|w| !w.starts_with("This design was built on the kernel route")).collect()
}

/// `s` saved as another version's design, the bytes of each body called one of `lost` damaged at
/// their start, so that they are no form this version knows. Returns those bytes too.
fn saved_with_lost(s: &Session, lost: &[&str], path: PathBuf) -> (PathBuf, Vec<Vec<u8>>) {
    saved_with(s, lost, path, |bytes| bytes[..8].copy_from_slice(b"NOFORM99"))
}

/// A stored body's scx record put to the format number 65535, which no build writes: the number
/// follows the kernel's mark and the record's own.
fn in_a_later_format(bytes: &mut [u8]) {
    let mark = b"SCXHELD3";
    let at = bytes.windows(mark.len()).position(|w| w == mark).unwrap() + mark.len() + 4;
    bytes[at..at + 2].copy_from_slice(&[0xff; 2]);
}

/// `s` saved as another version's design, the bytes of each body called one of `lost` changed by
/// `change`. Returns those bytes too.
fn saved_with(s: &Session, lost: &[&str], path: PathBuf, change: fn(&mut [u8])) -> (PathBuf, Vec<Vec<u8>>) {
    let saved = s.model.saved(&s.doc).unwrap();
    let bytes = solidcraft_io::write_design_container_with_cache(&s.doc, solidcraft_io::DesignCompression::Fast, None, Some(&saved)).unwrap();
    let mut archive = zip::ZipArchive::new(std::io::Cursor::new(&bytes)).unwrap();
    let mut parts: Vec<(String, Vec<u8>)> = Vec::new();
    for i in 0..archive.len() {
        let mut entry = archive.by_index(i).unwrap();
        let mut data = Vec::new();
        entry.read_to_end(&mut data).unwrap();
        parts.push((entry.name().unwrap().to_string(), data));
    }
    let at = |name: &str| parts.iter().position(|(n, _)| n == name).unwrap();
    let (manifest_at, payload_at) = (at("cache/model.json"), at("cache/bodies.bin"));
    let mut manifest: Value = serde_json::from_slice(&parts[manifest_at].1).unwrap();
    // The slices are places in the bodies unpacked; the part's checksum is of its packed bytes.
    let length = manifest["unpacked"].as_u64().unwrap() as usize;
    let mut bodies = solidcraft_io::unpacked_bodies_for_tests(&parts[payload_at].1, length).unwrap();
    let mut damaged = Vec::new();
    for name in lost {
        let records = manifest["model"]["model_bodies"].as_array().unwrap();
        let body = records.iter().rfind(|r| r["name"] == *name).unwrap()["body"].as_u64().unwrap() as usize;
        let slice = manifest["bodies"][body][0].as_u64().unwrap() as usize;
        let of = |k: usize| manifest["slices"][slice][k].as_u64().unwrap() as usize;
        let range = of(0)..of(0) + of(1);
        change(&mut bodies[range.clone()]);
        damaged.push(bodies[range].to_vec());
    }
    parts[payload_at].1 = solidcraft_io::packed_bodies_for_tests(&bodies);
    manifest["payload"] = json!(sha2::Sha256::digest(&parts[payload_at].1).iter().map(|b| format!("{b:02x}")).collect::<String>());
    manifest["evaluation"] = json!(format!("{}/x86_64-windows", "0".repeat(64)));
    manifest["app"] = json!("0.1.0");
    parts[manifest_at].1 = serde_json::to_vec(&manifest).unwrap();
    let mut zip = zip::ZipWriter::new(std::fs::File::create(&path).unwrap());
    for (name, data) in parts {
        zip.start_file(name, zip::write::SimpleFileOptions::default()).unwrap();
        zip.write_all(&data).unwrap();
    }
    zip.finish().unwrap();
    (path, damaged)
}

/// A 10 x 10 block "Read", `height` high, and a 20 x 10 x 5 block "Lost" beside it.
fn two_blocks(height: u32) -> Session {
    let mut s = Session::default();
    s.execute("solid.box", &json!({"body_name": "Read", "length": 10, "width": 10, "height": height})).unwrap();
    s.execute("solid.box", &json!({"body_name": "Lost", "corner": [50, 0, 0], "length": 20, "width": 10, "height": 5})).unwrap();
    s
}

/// The open says it once, of that body alone; the bytes go with the design through each save, and
/// opening the design again says nothing more of them.
#[test]
fn a_body_whose_saved_shape_cannot_be_read_is_rebuilt_said_and_kept_in_the_file() {
    let dir = tempfile::tempdir().unwrap();
    let (path, bytes) = saved_with_lost(&two_blocks(10), &["Lost"], dir.path().join("other.sc"));
    let whole = [("Read".to_string(), 1000.0), ("Lost".to_string(), 1000.0)];

    let (mut s, said) = open(&path);
    assert_eq!(said, [format!("Lost: {REBUILT}")]);
    assert_eq!(volumes(&s), whole);
    assert!(!s.is_dirty(), "keeping the bytes is no edit");

    let mut from = path;
    for name in ["first.sc", "second.sc"] {
        let to = dir.path().join(name);
        s.execute("file.save_as", &json!({"path": to})).unwrap();
        let kept = solidcraft_io::read_design(&std::fs::read(&to).unwrap()).unwrap().unread_bodies;
        let features = vec![s.doc.features[1].id];
        let want = UnreadBody {
            name: "Lost".into(),
            features,
            app: "0.1.0".into(),
            kernel: "scx".into(),
            bytes: bytes[0].as_slice().into(),
            record: None,
            opened: None,
        };
        assert_eq!(kept, [want], "{name}, from {from:?}");
        let (again, said) = open(&to);
        assert_eq!(said, [""; 0], "{name}");
        assert_eq!(volumes(&again), whole);
        (s, from) = (again, to);
    }
    // A plain JSON design has no place for them, so it is refused rather than losing them.
    let e = s.execute("file.save_as", &json!({"path": dir.path().join("plain.json")})).unwrap_err().to_string();
    assert!(e.contains("saved shapes this version can't read"), "{e}");
}

/// "Lost" without its history, in a record of a later format: no step can rebuild it, so it is
/// missing. Every open names it, before and after this version saved the design, and the bytes stay.
/// "Read" is in such a record too, but its step rebuilds it: only the first open says so.
#[test]
fn a_body_in_a_later_record_is_named_at_every_open_while_the_file_holds_it() {
    let dir = tempfile::tempdir().unwrap();
    let mut s = two_blocks(10);
    s.execute("body.remove_history", &json!({"body": "Lost"})).unwrap();
    let (cached, bytes) = saved_with(&s, &["Lost", "Read"], dir.path().join("cached.sc"), in_a_later_format);
    // The step that holds "Lost" has it in a record of its own, put to a later format too.
    let path = dir.path().join("later.sc");
    std::fs::copy(&cached, &path).unwrap();
    super::unreadable_body_tests::put_records_to_a_later_version(&path);
    let path = with_cache_of(&path, &cached, dir.path().join("other.sc"));
    let step = s.doc.features.iter().find(|f| f.name.starts_with("Lost")).unwrap().name.clone();
    let missing = format!(
        "Lost: its shape was saved, but this version of SolidCraft could not read it, and rebuilding it failed at {step}. The file still holds the saved shape, and saving the design keeps it there"
    );
    let mut from = path;
    let rebuilt = format!("Read: {REBUILT}");
    for (to, also) in [("first.sc", Some(rebuilt)), ("second.sc", None), ("third.sc", None)] {
        let (mut s, mut said) = open(&from);
        said.sort();
        assert_eq!(said, std::iter::once(missing.clone()).chain(also).collect::<Vec<_>>(), "{from:?}");
        assert_eq!(volumes(&s), [("Read".to_string(), 1000.0)]);
        let to = dir.path().join(to);
        s.execute("file.save_as", &json!({"path": to})).unwrap();
        let mut kept = solidcraft_io::read_design(&std::fs::read(&to).unwrap()).unwrap().unread_bodies;
        kept.sort_by(|a, b| a.name.cmp(&b.name));
        assert_eq!(kept.iter().map(|b| (b.name.as_str(), &b.bytes[..])).collect::<Vec<_>>(), [("Lost", &bytes[0][..]), ("Read", &bytes[1][..])]);
        from = to;
    }
    // A window says the same.
    let mut s = Session { open_stale: Some(Box::new(|_| ())), ..Session::default() };
    let said = open_in(&mut s, &from);
    assert!(said.contains(&missing), "{said:?}");
    // The app opens a design in steps.
    let mut steps = crate::OpenSteps::start(&json!({"path": from}), Default::default()).unwrap().expect("a design");
    while steps.step() {}
    let reply = steps.finish(&mut Session::default()).unwrap();
    assert!(reply["warnings"].as_array().unwrap().contains(&json!(missing)), "{reply}");
}

/// "Lost" without its history, in a design that this version saved and an older one saved again without
/// being able to show it, opened by this version: it is there, and the open says that it is back. It is
/// never called new, nor is the user told to remove it: the file may hold the only copy. So whether the
/// older version kept the shape beside the design or only the record its step holds, and in a window
/// once the design is rebuilt.
#[test]
fn a_body_without_history_an_older_version_could_not_show_is_back() {
    let dir = tempfile::tempdir().unwrap();
    let mut s = two_blocks(10);
    s.execute("body.remove_history", &json!({"body": "Lost"})).unwrap();
    let (whole, bytes) = saved_with(&s, &["Lost"], dir.path().join("whole.sc"), |_| ());
    // To the older version, stood in for by this one, the shape and the step's record are of a later form.
    let (cached, _) = saved_with(&s, &["Lost"], dir.path().join("cached.sc"), in_a_later_format);
    let unread = dir.path().join("unread.sc");
    std::fs::copy(&cached, &unread).unwrap();
    super::unreadable_body_tests::put_records_to_a_later_version(&unread);
    let (mut older, said) = open(&with_cache_of(&unread, &cached, dir.path().join("older.sc")));
    assert!(said.iter().any(|w| w.starts_with("Lost: its shape was saved")), "{said:?}");
    assert_eq!(volumes(&older), [("Read".to_string(), 1000.0)]);
    let again = dir.path().join("again.sc");
    older.execute("file.save_as", &json!({"path": again})).unwrap();

    let back =
        ["Lost (1000.000 mm³) is back: its shape was in the file, but the version of SolidCraft that saved this design last could not show it"];
    for beside in [true, false] {
        let path = with_its_records_readable(&again, &whole, beside.then_some(&bytes[0]), dir.path().join(format!("back-{beside}.sc")));
        let (mut s, said) = open(&path);
        assert_eq!(said, back, "kept beside the design: {beside}");
        let mut got = volumes(&s);
        got.sort_by(|a, b| a.0.cmp(&b.0));
        assert_eq!(got, [("Lost".to_string(), 1000.0), ("Read".to_string(), 1000.0)]);
        assert!(!s.is_dirty());
        // Saved by this version, there is nothing more to say.
        let to = dir.path().join("own.sc");
        s.execute("file.save_as", &json!({"path": to})).unwrap();
        assert_eq!(open(&to).1, [""; 0]);

        let mut s = Session { open_stale: Some(Box::new(|_| ())), ..Session::default() };
        let mut said = open_in(&mut s, &path);
        said.extend(s.settle_recheck(true));
        assert!(said.iter().any(|w| w == back[0]), "{said:?}");
        assert!(!said.iter().any(|w| w.contains("remove it") || w.contains("was not in the design")), "{said:?}");
        assert!(volumes(&s).contains(&("Lost".to_string(), 1000.0)));
    }
}

/// The design at `again` as a version finds it that reads the record its one step holds, which is as in
/// `whole`: the model cache is another version's to it. `beside` are the readable bytes of the shape kept
/// beside the design, without what older versions did not say of it; `None` leaves that shape out.
fn with_its_records_readable(again: &Path, whole: &Path, beside: Option<&Vec<u8>>, to: PathBuf) -> PathBuf {
    let hex = |data: &[u8]| sha2::Sha256::digest(data).iter().map(|b| format!("{b:02x}")).collect::<String>();
    let names = |path: &Path| -> Vec<String> {
        let archive = zip::ZipArchive::new(std::fs::File::open(path).unwrap()).unwrap();
        archive.file_names().map(|name| name.unwrap().into_owned()).collect()
    };
    let record = |path: &Path| names(path).into_iter().find(|name| name.ends_with(".records")).unwrap();
    let (unreadable, readable) = (record(again), record(whole));
    assert_ne!(unreadable, readable);
    let digest = |name: &str| name.trim_start_matches("blobs/").trim_end_matches(".records").to_string();
    let document = String::from_utf8(part_of(again, "document.json")).unwrap().replace(&digest(&unreadable), &digest(&readable)).into_bytes();
    let mut zip = zip::ZipWriter::new(std::fs::File::create(&to).unwrap());
    for name in names(again) {
        let json = || serde_json::from_slice::<Value>(&part_of(again, &name)).unwrap();
        let (name, data) = match name.as_str() {
            "document.json" => (name, document.clone()),
            "cache/model.json" => {
                let mut manifest = json();
                manifest["document"] = json!(hex(&document));
                manifest["evaluation"] = json!(format!("{}/x86_64-windows", "0".repeat(64)));
                (name, serde_json::to_vec(&manifest).unwrap())
            }
            "cache/unread.json" | "cache/unread.bin" if beside.is_none() => continue,
            "cache/unread.json" => {
                let mut kept = json();
                kept["payload"] = json!(hex(beside.unwrap()));
                for body in kept["bodies"].as_array_mut().unwrap() {
                    let body = body.as_object_mut().unwrap();
                    body.remove("steps");
                    body.remove("record");
                }
                (name, serde_json::to_vec(&kept).unwrap())
            }
            "cache/unread.bin" => (name, beside.unwrap().clone()),
            _ if name == unreadable => (readable.clone(), part_of(whole, &readable)),
            _ => {
                let data = part_of(again, &name);
                (name, data)
            }
        };
        zip.start_file(name, zip::write::SimpleFileOptions::default()).unwrap();
        zip.write_all(&data).unwrap();
    }
    zip.finish().unwrap();
    to
}

/// Of the shapes a design keeps, only those are told of again whose body is missing for them: not one
/// this version reads by now, nor one whose steps are gone or build.
#[test]
fn a_kept_shape_is_told_of_again_only_where_its_body_is_missing_for_it() {
    let dir = tempfile::tempdir().unwrap();
    let mut design = two_blocks(10);
    design.execute("solid.fillet", &json!({"edges": [[60, 0, 5]], "radius": 1})).unwrap();
    let kept = |name: &str, change: fn(&mut [u8])| saved_with(&two_blocks(10), &["Lost"], dir.path().join(name), change).1.remove(0);
    let (whole, later) = (kept("whole.sc", |_| ()), kept("later.sc", in_a_later_format));
    let ids: Vec<u64> = design.doc.features.iter().map(|f| f.id).collect();
    let body = |name: &str, made: u64, bytes: &[u8]| UnreadBody {
        name: name.into(),
        features: vec![made],
        app: "0.1.0".into(),
        kernel: "scx".into(),
        bytes: bytes.into(),
        record: None,
        opened: None,
    };
    let mut doc = (*design.doc).clone();
    // The third step fails, the others build.
    if let solidcraft_doc::FeatureKind::Fillet { radius, .. } = &mut doc.features[2].kind {
        *radius = "50".into();
    }
    let missing = body("Gone", ids[2], &later);
    doc.unread_bodies = vec![
        missing.clone(),
        body("Gone", ids[2], &whole),
        body("Gone", ids[0], &later),
        body("Gone", ids[2] + 100, &later),
        body("Read", ids[0], &later),
    ];
    let s = Session::new(doc);
    assert!(s.model.result(ids[2]).unwrap().error.is_some());
    assert_eq!(super::unread_saved::to_tell(&s, &[]), [missing]);
}

/// The design at `design` with the model cache of `cached`, its key the bytes of the design.
fn with_cache_of(design: &Path, cached: &Path, to: PathBuf) -> PathBuf {
    let mut manifest: Value = serde_json::from_slice(&part_of(cached, "cache/model.json")).unwrap();
    let document = part_of(design, "document.json");
    manifest["document"] = json!(sha2::Sha256::digest(&document).iter().map(|b| format!("{b:02x}")).collect::<String>());
    let mut archive = zip::ZipArchive::new(std::fs::File::open(design).unwrap()).unwrap();
    let mut zip = zip::ZipWriter::new(std::fs::File::create(&to).unwrap());
    let mut put = |name: &str, data: &[u8]| {
        zip.start_file(name, zip::write::SimpleFileOptions::default()).unwrap();
        zip.write_all(data).unwrap();
    };
    for i in 0..archive.len() {
        let name = archive.by_index(i).unwrap().name().unwrap().to_string();
        if !name.starts_with("cache/") {
            put(&name, &part_of(design, &name));
        }
    }
    put("cache/model.json", &serde_json::to_vec(&manifest).unwrap());
    put("cache/bodies.bin", &part_of(cached, "cache/bodies.bin"));
    zip.finish().unwrap();
    to
}

/// A window does not take that model for the design's, which would show it without the body: it
/// opens rebuilt, and says the same.
#[test]
fn a_window_opens_a_design_with_an_unreadable_body_rebuilt() {
    let dir = tempfile::tempdir().unwrap();
    let (path, _) = saved_with_lost(&two_blocks(10), &["Lost"], dir.path().join("other.sc"));
    let mut s = Session { open_stale: Some(Box::new(|_| panic!("a model without the body is shown"))), ..Session::default() };
    assert_eq!(open_in(&mut s, &path), [format!("Lost: {REBUILT}")]);
    assert_eq!(volumes(&s).len(), 2);
    assert!(!s.rechecking());
}

/// The bodies that do open are compared all the same: "Read", saved 12 high and rebuilt 10 high,
/// is kept as it was saved.
#[test]
fn the_other_bodies_are_still_kept_as_they_were_saved() {
    let dir = tempfile::tempdir().unwrap();
    let (tall, _) = saved_with_lost(&two_blocks(12), &["Lost"], dir.path().join("tall.sc"));
    // The design says 10; the bodies are those of 12.
    let (low, _) = saved_with_lost(&two_blocks(10), &["Lost"], dir.path().join("low.sc"));
    let path = with_model_of(&low, &tall, dir.path().join("mixed.sc"));
    let (s, said) = open(&path);
    assert_eq!(said.len(), 2, "{said:?}");
    assert_eq!(said[0], format!("Lost: {REBUILT}"));
    assert!(said[1].starts_with("Read came out differently"), "{said:?}");
    let mut got = volumes(&s);
    got.sort_by(|a, b| a.0.cmp(&b.0));
    assert_eq!(got, [("Lost".to_string(), 1000.0), ("Read".to_string(), 1200.0)]);
}

/// The design of `design` with the model cache of `model`, as if that version had built it so.
fn with_model_of(design: &Path, model: &Path, to: PathBuf) -> PathBuf {
    let part = |path: &Path, name: &str| {
        let mut data = Vec::new();
        zip::ZipArchive::new(std::fs::File::open(path).unwrap()).unwrap().by_name(name).unwrap().read_to_end(&mut data).unwrap();
        data
    };
    let own: Value = serde_json::from_slice(&part(design, "cache/model.json")).unwrap();
    let mut manifest: Value = serde_json::from_slice(&part(model, "cache/model.json")).unwrap();
    manifest["document"] = own["document"].clone();
    let mut archive = zip::ZipArchive::new(std::fs::File::open(design).unwrap()).unwrap();
    let mut zip = zip::ZipWriter::new(std::fs::File::create(&to).unwrap());
    for i in 0..archive.len() {
        let name = archive.by_index(i).unwrap().name().unwrap().to_string();
        let data = match name.as_str() {
            "cache/model.json" => serde_json::to_vec(&manifest).unwrap(),
            "cache/bodies.bin" => part(model, &name),
            _ => part(design, &name),
        };
        zip.start_file(name, zip::write::SimpleFileOptions::default()).unwrap();
        zip.write_all(&data).unwrap();
    }
    zip.finish().unwrap();
    to
}

/// `design`'s file with the model cache of `model`, "Read" in it in a later format, opened and saved by
/// this version after `edit`. Returns the saved file, and "Read"'s bytes as the later version wrote them.
fn saved_without_reading(dir: &Path, design: &Session, model: &Session, edit: impl FnOnce(&mut Session)) -> (PathBuf, Vec<u8>) {
    let (own, _) = saved_with(design, &[], dir.join("own.sc"), |_| ());
    let (later, _) = saved_with(model, &["Read"], dir.join("later.sc"), in_a_later_format);
    let (_, mut bytes) = saved_with(model, &["Read"], dir.join("whole.sc"), |_| ());
    let (mut s, said) = open(&with_model_of(&own, &later, dir.join("unread.sc")));
    assert!(said.contains(&format!("Read: {REBUILT}")), "{said:?}");
    edit(&mut s);
    let to = dir.join("kept.sc");
    s.execute("file.save_as", &json!({"path": to})).unwrap();
    (to, bytes.remove(0))
}

/// The file at `path` as a version finds it that reads the shape kept in it, `bytes`: its model cache
/// is another version's to it. `said` changes what the file says of the shape.
fn read_by_a_later_version(path: &Path, bytes: &[u8], to: PathBuf, said: fn(&mut Value)) -> PathBuf {
    let hex = |data: &[u8]| json!(sha2::Sha256::digest(data).iter().map(|b| format!("{b:02x}")).collect::<String>());
    let mut archive = zip::ZipArchive::new(std::fs::File::open(path).unwrap()).unwrap();
    let mut zip = zip::ZipWriter::new(std::fs::File::create(&to).unwrap());
    for i in 0..archive.len() {
        let name = archive.by_index(i).unwrap().name().unwrap().to_string();
        let mut data = part_of(path, &name);
        let mut change = |by: &dyn Fn(&mut Value)| {
            let mut value: Value = serde_json::from_slice(&data).unwrap();
            by(&mut value);
            data = serde_json::to_vec(&value).unwrap();
        };
        match name.as_str() {
            "cache/model.json" => change(&|v| v["evaluation"] = json!(format!("{}/x86_64-windows", "0".repeat(64)))),
            "cache/unread.json" => change(&|v| {
                v["payload"] = hex(bytes);
                v["bodies"].as_array_mut().unwrap().iter_mut().for_each(said);
            }),
            "cache/unread.bin" => data = bytes.to_vec(),
            _ => {}
        }
        zip.start_file(name, zip::write::SimpleFileOptions::default()).unwrap();
        zip.write_all(&data).unwrap();
    }
    zip.finish().unwrap();
    to
}

fn kept_in(path: &Path) -> Vec<UnreadBody> {
    solidcraft_io::read_design(&std::fs::read(path).unwrap()).unwrap().unread_bodies
}

/// A version that reads the shape an earlier one could not, of a design whose steps are unchanged, has
/// "Read" as it was first saved, 12 high, whether the earlier one's rebuild of it (10 or 11 high) is its
/// own or not. It says so as of any saved body, and needs the kept bytes no more.
#[test]
fn a_kept_shape_is_the_saved_one_again_for_a_version_that_reads_it() {
    let dir = tempfile::tempdir().unwrap();
    let (kept, bytes) = saved_without_reading(dir.path(), &two_blocks(10), &two_blocks(12), |_| ());
    let (other, _) = saved_with(&two_blocks(11), &[], dir.path().join("eleven.sc"), |_| ());
    let later = read_by_a_later_version(&kept, &bytes, dir.path().join("read.sc"), |_| ());
    let differs = with_model_of(&later, &other, dir.path().join("differs.sc"));
    for path in [&later, &differs] {
        let (mut s, said) = open(path);
        assert_eq!(said.len(), 1, "{said:?}");
        assert!(said[0].starts_with("Read came out differently"), "{said:?}");
        let mut got = volumes(&s);
        got.sort_by(|a, b| a.0.cmp(&b.0));
        assert_eq!(got, [("Lost".to_string(), 1000.0), ("Read".to_string(), 1200.0)], "{path:?}");
        let to = dir.path().join("again.sc");
        s.execute("file.save_as", &json!({"path": to})).unwrap();
        assert_eq!(kept_in(&to), []);
        // A window shows it at once.
        let mut s = Session { open_stale: Some(Box::new(|_| ())), ..Session::default() };
        open_in(&mut s, path);
        assert!(volumes(&s).contains(&("Read".to_string(), 1200.0)), "{path:?}: {:?}", volumes(&s));
    }
}

/// A round the earlier version could not make: 10 long, 2 in radius, it takes (4 - pi) x 10 off the block.
#[test]
fn a_kept_shape_comes_back_where_the_step_that_made_it_failed_meanwhile() {
    let dir = tempfile::tempdir().unwrap();
    let mut whole = two_blocks(10);
    whole.execute("solid.fillet", &json!({"edges": [[5, 0, 10]], "radius": 2})).unwrap();
    let mut doc = (*whole.doc).clone();
    if let solidcraft_doc::FeatureKind::Fillet { radius, .. } = &mut doc.features[2].kind {
        *radius = "50".into();
    }
    let own = dir.path().join("fails.sc");
    std::fs::write(&own, solidcraft_io::write_design_container(&doc).unwrap()).unwrap();
    let (later, _) = saved_with(&whole, &["Read"], dir.path().join("later.sc"), in_a_later_format);
    let (_, bytes) = saved_with(&whole, &["Read"], dir.path().join("whole.sc"), |_| ());
    let (mut s, said) = open(&with_cache_of(&own, &later, dir.path().join("unread.sc")));
    assert!(said.iter().any(|w| w.starts_with("Read: its shape was saved")), "{said:?}");
    let kept = dir.path().join("kept.sc");
    s.execute("file.save_as", &json!({"path": kept})).unwrap();
    let (s, said) = open(&read_by_a_later_version(&kept, &bytes[0], dir.path().join("read.sc"), |_| ()));
    let volume = volumes(&s).into_iter().find(|(name, _)| name == "Read").unwrap().1;
    assert_eq!(volume, (1000.0 - (4.0 - std::f64::consts::PI) * 10.0).round(), "{said:?}");
}

/// Steps changed after the open leave the kept shape out of the file: it is another design's. A change
/// that was undone does not.
#[test]
fn a_kept_shape_stays_in_the_file_only_as_long_as_the_steps_are_its_own() {
    let taller = |s: &mut Session| {
        let mut doc = (*s.doc).clone();
        if let solidcraft_doc::FeatureKind::Box { height, .. } = &mut doc.features[0].kind {
            *height = "15".into();
        }
        s.set_doc(doc);
        s.refresh();
    };
    let dir = tempfile::tempdir().unwrap();
    let (changed, _) = saved_without_reading(dir.path(), &two_blocks(10), &two_blocks(12), taller);
    assert_eq!(kept_in(&changed), []);
    let (back, _) = saved_without_reading(dir.path(), &two_blocks(10), &two_blocks(12), |s| {
        let before = s.doc.clone();
        taller(s);
        s.set_doc((*before).clone());
        s.refresh();
    });
    let kept = kept_in(&back);
    assert!(kept.len() == 1 && kept[0].goes_back(), "{kept:?}");
}

/// A file of a version that did not say whether the steps are unchanged: what the steps build is shown,
/// and the open says once that there is another shape.
#[test]
fn a_kept_shape_of_unknown_steps_is_said_where_it_differs() {
    let dir = tempfile::tempdir().unwrap();
    let unsaid: fn(&mut Value) = |v| {
        let v = v.as_object_mut().unwrap();
        assert!(v.remove("steps").is_some() && v.remove("record").is_some());
    };
    for (saved, told) in [(12, 1), (10, 0)] {
        let (kept, bytes) = saved_without_reading(dir.path(), &two_blocks(10), &two_blocks(saved), |_| ());
        let (mut s, said) = open(&read_by_a_later_version(&kept, &bytes, dir.path().join("read.sc"), unsaid));
        assert_eq!(said.len(), told, "{said:?}");
        assert!(said.iter().all(|w| w.starts_with("Read: the file also holds another shape of it")), "{said:?}");
        assert!(volumes(&s).contains(&("Read".to_string(), 1000.0)));
        assert!(!s.is_dirty());
        let to = dir.path().join("again.sc");
        s.execute("file.save_as", &json!({"path": to})).unwrap();
        assert_eq!(kept_in(&to), []);
    }
}

/// Where rebuilding fails on such a body, the open says that its shape was saved and that the file
/// still holds it: a feature that changed it when it was saved fails now, or the body is not built.
#[test]
fn a_body_that_cannot_be_rebuilt_either_is_said_to_be_still_in_the_file() {
    let mut s = Session::default();
    s.execute("solid.box", &json!({"body_name": "Block", "length": 10, "width": 10, "height": 10})).unwrap();
    s.execute("solid.fillet", &json!({"edges": [[5, 0, 10]], "radius": 2})).unwrap();
    let round = s.doc.features[1].id;
    let mut doc = (*s.doc).clone();
    if let solidcraft_doc::FeatureKind::Fillet { radius, .. } = &mut doc.features[1].kind {
        *radius = "50".into();
    }
    let s = Session::new(doc);
    assert!(s.model.result(round).unwrap().error.is_some());
    let body = |name: &str, features: Vec<u64>| UnreadBody {
        name: name.into(),
        features,
        app: "0.1.0".into(),
        kernel: "x".into(),
        bytes: b"x".into(),
        record: None,
        opened: None,
    };
    let made = s.doc.features[0].id;
    let said = super::unread_saved::notices(&s, &[body("Block", vec![made, round]), body("Gone", vec![made]), body("Block", vec![made])]);
    let still = "The file still holds the saved shape, and saving the design keeps it there";
    assert_eq!(said.len(), 3, "{said:?}");
    assert!(said[0].starts_with("Block: its shape was saved") && said[0].contains(&s.doc.features[1].name) && said[0].ends_with(still), "{said:?}");
    assert!(said[1].starts_with("Gone: its shape was saved") && said[1].contains("no longer builds") && said[1].ends_with(still), "{said:?}");
    assert_eq!(said[2], format!("Block: {REBUILT}"));
}

/// `s` saved, its model called `form` and its bodies' bytes made ones no version knows. Returns the
/// file's bodies part.
fn saved_in_a_later_form(s: &Session, form: &str, path: &Path) -> Vec<u8> {
    let own = path.with_extension("own.sc");
    saved_with_lost(s, &["Read", "Lost"], own.clone());
    let mut manifest: Value = serde_json::from_slice(&part_of(&own, "cache/model.json")).unwrap();
    manifest["format"] = json!(form);
    manifest["app"] = json!("9.1.0");
    // What a later version adds stays as it came too.
    manifest["later"] = json!({"packed": [1, 2, 3]});
    let mut archive = zip::ZipArchive::new(std::fs::File::open(&own).unwrap()).unwrap();
    let mut zip = zip::ZipWriter::new(std::fs::File::create(path).unwrap());
    for i in 0..archive.len() {
        let name = archive.by_index(i).unwrap().name().unwrap().to_string();
        let data = if name == "cache/model.json" { serde_json::to_vec(&manifest).unwrap() } else { part_of(&own, &name) };
        zip.start_file(name, zip::write::SimpleFileOptions::default()).unwrap();
        zip.write_all(&data).unwrap();
    }
    zip.finish().unwrap();
    part_of(path, "cache/bodies.bin")
}

fn part_of(path: &Path, name: &str) -> Vec<u8> {
    let mut data = Vec::new();
    zip::ZipArchive::new(std::fs::File::open(path).unwrap()).unwrap().by_name(name).unwrap().read_to_end(&mut data).unwrap();
    data
}

const LATER: &str = "This design was saved by a newer version of SolidCraft (9.1.0), and this version can't read the shapes saved with it. What you see is rebuilt from its steps and may look different.";

/// `path` holds the model it was opened with: the same bodies part, and a manifest that differs
/// from `first`'s in nothing but the name of the design's bytes, which are this file's.
fn holds_the_later_model(path: &Path, first: &Path, bodies: &[u8]) {
    assert!(part_of(path, "cache/bodies.bin") == bodies, "{path:?}");
    let read = |path: &Path| serde_json::from_slice::<Value>(&part_of(path, "cache/model.json")).unwrap();
    let (mut now, mut then) = (read(path), read(first));
    let digest: String = sha2::Sha256::digest(part_of(path, "document.json")).iter().map(|b| format!("{b:02x}")).collect();
    assert_eq!(now["document"], json!(digest), "{path:?}");
    now["document"].take();
    then["document"].take();
    assert_eq!(now, then, "{path:?}");
}

/// A form of a later number, or of another word: the design is rebuilt from its steps, the open
/// says so once, and the model goes with the design through each save.
#[test]
fn a_model_in_a_later_form_is_said_and_kept_through_saves() {
    for form in ["solidcraft-model-cache/99", "solidcraft-model-cache/99+rib-draft", "solidcraft-packed/1"] {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("later.sc");
        let bodies = saved_in_a_later_form(&two_blocks(10), form, &path);
        let mut from = path.clone();
        for name in ["first.sc", "second.sc"] {
            let (mut s, said) = open(&from);
            assert_eq!(said.len(), 1, "{form}: {said:?}");
            assert!(said[0].starts_with(LATER) && !said[0].contains("could not be rebuilt"), "{said:?}");
            assert_eq!(volumes(&s), [("Read".to_string(), 1000.0), ("Lost".to_string(), 1000.0)]);
            assert!(!s.is_dirty(), "keeping it is no edit");
            let to = dir.path().join(name);
            let saved = s.execute("file.save_as", &json!({"path": to})).unwrap();
            assert!(!saved.to_string().contains("newer version"), "{saved}");
            holds_the_later_model(&to, &path, &bodies);
            from = to;
        }
        // Plain JSON has no place for it: refused rather than losing it.
        let (mut s, _) = open(&from);
        let e = s.execute("file.save_as", &json!({"path": dir.path().join("plain.json")})).unwrap_err().to_string();
        assert!(e.contains("saved shapes this version can't read"), "{e}");
    }
}

/// An edit makes the shapes wrong: the save leaves them out, says so once and names the file that
/// still has them. Undoing the edit brings them back, as the design builds them again.
#[test]
fn a_model_in_a_later_form_is_left_out_once_the_design_is_changed() {
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("later.sc");
    let bodies = saved_in_a_later_form(&two_blocks(10), "solidcraft-model-cache/99", &path);
    let first = dir.path().join("copy.sc");
    std::fs::copy(&path, &first).unwrap();
    let (mut s, _) = open(&path);
    s.execute("solid.box", &json!({"body_name": "New", "corner": [0, 50, 0], "length": 5, "width": 5, "height": 5})).unwrap();
    let saved = s.execute("file.save", &json!({"path": path})).unwrap();
    let said: Vec<&str> =
        saved["warnings"].as_array().into_iter().flatten().filter_map(Value::as_str).filter(|w| w.contains("newer version")).collect();
    assert_eq!(said.len(), 1, "{saved}");
    assert!(said[0].contains("are not in the file any more") && said[0].contains(".bak"), "{said:?}");
    assert!(part_of(&dir.path().join("later.sc.bak"), "cache/bodies.bin") == bodies);
    // The file has this version's own model, and says nothing of another.
    assert_eq!(open(&path).1, [""; 0]);
    let again = s.execute("file.save", &json!({"path": path})).unwrap();
    assert!(!again.to_string().contains("newer version"), "said once: {again}");

    s.execute("edit.undo", &json!({})).unwrap();
    s.execute("file.save", &json!({"path": path})).unwrap();
    holds_the_later_model(&path, &first, &bodies);
}

/// The steps that fail here are named, for the user to look at.
#[test]
fn a_model_in_a_later_form_names_the_steps_that_did_not_build() {
    let mut s = two_blocks(10);
    s.execute("solid.fillet", &json!({"edges": [[5, 0, 10]], "radius": 2})).unwrap();
    let round = s.doc.features[2].name.clone();
    let mut doc = (*s.doc).clone();
    if let solidcraft_doc::FeatureKind::Fillet { radius, .. } = &mut doc.features[2].kind {
        *radius = "50".into();
    }
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("later.sc");
    let bodies = saved_in_a_later_form(&Session::new(doc), "solidcraft-model-cache/99", &path);
    let (mut s, said) = open(&path);
    let said: Vec<&String> = said.iter().filter(|w| w.starts_with(LATER)).collect();
    assert_eq!(said.len(), 1);
    assert!(said[0].contains(&format!("{round} could not be rebuilt.")), "{said:?}");
    let to = dir.path().join("saved.sc");
    let saved = s.execute("file.save_as", &json!({"path": to})).unwrap();
    assert!(!saved.to_string().contains("Model cache saved partially"), "{saved}");
    holds_the_later_model(&to, &path, &bodies);
}

/// The volume of "Lost" in [`two_unusual_blocks`], which no other test's body has.
const UNWRITABLE: f64 = 20.0 * 10.0 * 5.0317;

/// Blocks "Read", 10 x 10 x `height`, and "Lost", which [`UNWRITABLE`] keeps from being written.
fn two_unusual_blocks(height: u32) -> Session {
    let mut s = Session::default();
    s.execute("solid.box", &json!({"body_name": "Read", "length": 10, "width": 10, "height": height})).unwrap();
    s.execute("solid.box", &json!({"body_name": "Lost", "corner": [50, 0, 0], "length": 20, "width": 10, "height": 5.0317})).unwrap();
    s
}

/// A body its kernel can't write: the save keeps the other and names that one in words a user can
/// read; the same version opens the design whole and without a word.
#[test]
fn a_body_that_cannot_be_written_is_named_by_the_save_and_leaves_the_other_in_the_file() {
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("own.sc");
    let mut s = two_unusual_blocks(10);
    let feature = s.doc.features[1].name.clone();
    let held = solidcraft_kernel::unwritable_for_tests(UNWRITABLE);
    let saved = s.execute("file.save_as", &json!({"path": path})).unwrap();
    drop(held);
    let said = format!(
        "Model cache saved partially: body 'Lost' in feature '{feature}' could not be stored exactly; 1 feature left without a cached state, which opening this design will evaluate again."
    );
    assert!(saved["warnings"].as_array().unwrap().iter().any(|w| *w == json!(said)), "{saved}");
    assert!(saved.get("cache_not_saved").is_none(), "{saved}");

    let (again, said) = open(&path);
    assert_eq!(said, [""; 0]);
    assert_eq!(volumes(&again), [("Read".to_string(), 1000.0), ("Lost".to_string(), 1006.0)]);
    // All its evaluations since it was opened: the last one, once the file is read, finds every step built.
    assert_eq!(again.model.recomputed, 1, "the block that was written is not built again");
}

/// Another version compares the body that was written with its rebuild, keeps it as it was saved,
/// and says of the other that it can't tell; it never takes it for a new body or a lost one.
#[test]
fn another_version_keeps_the_written_body_and_says_which_one_the_file_lacks() {
    let dir = tempfile::tempdir().unwrap();
    let held = solidcraft_kernel::unwritable_for_tests(UNWRITABLE);
    let (tall, _) = saved_with_lost(&two_unusual_blocks(12), &[], dir.path().join("tall.sc"));
    let (low, _) = saved_with_lost(&two_unusual_blocks(10), &[], dir.path().join("low.sc"));
    drop(held);
    let lacks = "Lost: its shape could not be saved with the design, so what is shown is rebuilt and may differ from it";
    let (s, said) = open(&low);
    assert_eq!(said, [lacks]);
    assert_eq!(volumes(&s), [("Read".to_string(), 1000.0), ("Lost".to_string(), 1006.0)]);

    let (s, said) = open(&with_model_of(&low, &tall, dir.path().join("mixed.sc")));
    assert_eq!((said.len(), said[0].as_str()), (2, lacks), "{said:?}");
    assert!(said[1].starts_with("Read came out differently"), "{said:?}");
    let mut got = volumes(&s);
    got.sort_by(|a, b| a.0.cmp(&b.0));
    assert_eq!(got, [("Lost".to_string(), 1006.0), ("Read".to_string(), 1200.0)]);
}

/// Each face name a link carries, with the middle of its face, by body.
fn linked_faces(s: &Session, feature: u64) -> Vec<Vec<(String, [f64; 3])>> {
    let carried = s.doc.feature(feature).unwrap().link_faces.clone();
    let state = s.model.state();
    let of = |(names, body): (&Vec<String>, &solidcraft_doc::ModelBody)| {
        assert_eq!(names.len(), body.body.face_count());
        let middle = |i: usize| body.body.face_centroid(i).unwrap().unwrap().1;
        let mut faces: Vec<_> = names.iter().enumerate().map(|(i, n)| (n.clone(), middle(i))).map(|(n, p)| (n, [p.x, p.y, p.z])).collect();
        faces.sort_by(|a, b| a.0.cmp(&b.0));
        faces
    };
    carried.iter().zip(&state.bodies).map(of).collect()
}

/// A design with such a body is linked all the same: its bodies come as STEP text, each the same
/// shape, and every face keeps its name.
#[test]
fn a_design_with_a_body_that_cannot_be_written_is_linked_with_its_shapes_and_face_names() {
    let dir = tempfile::tempdir().unwrap();
    let part = dir.path().join("part.sc");
    two_unusual_blocks(10).execute("file.save_as", &json!({"path": part})).unwrap();
    let insert = || {
        let mut s = Session::default();
        let feature = s.execute("component.insert_design", &json!({"path": part})).unwrap()["feature"].as_u64().unwrap();
        (s, feature)
    };
    let (plain, plain_feature) = insert();
    let held = solidcraft_kernel::unwritable_for_tests(UNWRITABLE);
    let (mut s, feature) = insert();
    let kind = &s.doc.feature(feature).unwrap().kind;
    let solidcraft_doc::FeatureKind::Import { step, records, .. } = kind else { panic!("{kind:?}") };
    assert!(!step.is_empty() && records.is_none());
    assert_eq!(volumes(&s), volumes(&plain));
    let (now, then) = (linked_faces(&s, feature), linked_faces(&plain, plain_feature));
    assert_eq!(now.iter().map(Vec::len).collect::<Vec<_>>(), [6, 6]);
    for ((name, at), (other, was)) in now.iter().flatten().zip(then.iter().flatten()) {
        assert!(!name.is_empty() && name == other, "{name:?} {other:?}");
        assert!(at.iter().zip(was).all(|(a, b)| (a - b).abs() < 1e-6), "{name}: {at:?} {was:?}");
    }
    // Update Links brings a changed one the same way.
    let mut taller = two_unusual_blocks(11);
    taller.execute("file.save_as", &json!({"path": part})).unwrap();
    let updated = s.execute("component.update_links", &json!({})).unwrap();
    assert_eq!(updated["updated"].as_array().map(Vec::len), Some(1), "{updated}");
    assert_eq!(volumes(&s).iter().map(|(_, v)| *v).collect::<Vec<_>>(), [1100.0, 1006.0]);
    drop(held);
}

/// An independent copy of a component keeps such a body, and what is on its faces, too.
#[test]
fn a_body_that_cannot_be_written_is_kept_in_an_independent_copy() {
    let mut s = Session::default();
    s.execute("solid.box", &json!({"length": 2, "width": 3, "height": 4.0317, "body_name": "Cube", "operation": "new"})).unwrap();
    let part = s.execute("component.create", &json!({"name": "Part", "grounded": false})).unwrap()["component"].as_u64().unwrap();
    s.execute("component.move_bodies", &json!({"component": part, "bodies": ["Cube"]})).unwrap();
    s.execute("component.activate", &json!({"component": 0})).unwrap();
    let held = solidcraft_kernel::unwritable_for_tests(2.0 * 3.0 * 4.0317);
    let reply = s.execute("component.paste_new", &json!({"component": part, "translate": [20, 0, 0]})).unwrap();
    drop(held);
    assert_eq!((&reply["frozen_bodies"], &reply["notices"]), (&json!(["Cube"]), &json!([])), "{reply}");
    let state = s.model.state();
    let sizes: Vec<f64> = state.bodies.iter().map(|b| solidcraft_kernel::measure(&b.body).unwrap().volume).collect();
    assert_eq!(sizes.len(), 2);
    assert!(sizes.iter().all(|v| (v - 2.0 * 3.0 * 4.0317).abs() < 1e-6), "{sizes:?}");
}

/// Where STEP text can't stand in, the refusal names the body and why; where every body can be written,
/// it has nothing to say.
#[test]
fn a_body_that_cannot_be_written_beside_a_flawed_one_is_refused_by_name() {
    let s = two_unusual_blocks(10);
    let state = s.model.state();
    let issue = solidcraft_kernel::ImportIssue {
        kind: solidcraft_kernel::IssueKind::NeedsRepair,
        item: None,
        part: "Read".into(),
        paths: Vec::new(),
        faces: 0,
        times: 1,
        detail: "solid 'Read': needs repair".into(),
    };
    let entry = |i: usize, issues| solidcraft_kernel::NativeRecordBody { name: state.bodies[i].name.clone(), body: &state.bodies[i].body, issues };
    let bodies = [entry(0, vec![issue]), entry(1, Vec::new())];
    assert!(super::remove_history::step_for_unrecordable("Part", &bodies).is_none());
    let held = solidcraft_kernel::unwritable_for_tests(UNWRITABLE);
    let refused = super::remove_history::step_for_unrecordable("Part", &bodies).unwrap().err().unwrap();
    drop(held);
    assert!(refused.starts_with("the shape of Lost can't be stored exactly.") && refused.contains("wrong with Read"), "{refused}");
}
