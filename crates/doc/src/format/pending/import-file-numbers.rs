//! An `Import` feature made by this build saves `file_numbers: true` (behaviour decision 317): the
//! bodies of its STEP text go by their places in the file. Older designs have no such field, so
//! nothing in them is rewritten: their imports keep the order scx 0.8.0 gave the bodies, and a
//! `body_index` or a feature after them finds the body it found. The last release warns about the
//! newer format, reads the bodies in the older order, keeps the field it cannot read and saves it
//! back (`crates/doc/src/newer_file.rs`).

#[cfg(test)]
mod tests {
    use serde_json::json;

    /// An Import that has the mark saves it and opens with it again; one without it, as a design
    /// saved before has it, opens without it and is saved without it, whatever else it says.
    #[test]
    fn file_numbers_are_saved_only_on_imports_that_have_it() {
        let d = crate::Document::new("A");
        let mut file: serde_json::Value = serde_json::from_str(&d.to_json()).unwrap();
        let feature = |id: u64, name: &str| {
            json!({
                "id": id,
                "name": name,
                "suppressed": false,
                "type": "import",
                "file": "datums.step",
                "step": "ISO-10303-21;\nEND-ISO-10303-21;",
                "param_names": []
            })
        };
        let mut newer = feature(2, "Import2");
        newer["file_numbers"] = json!(true);
        let mut older = feature(1, "Import1");
        older["main_shapes_only"] = json!(true);
        file["features"] = json!([older, newer]);
        let opened = crate::format::read(&file.to_string()).unwrap();
        assert_eq!(opened.features.iter().map(|f| f.step_read_as().file_numbers).collect::<Vec<_>>(), [false, true]);
        assert_eq!(opened.features.iter().map(|f| f.step_read_as().main_shapes_only).collect::<Vec<_>>(), [true, false]);
        let saved: serde_json::Value = serde_json::from_str(&opened.to_json()).unwrap();
        assert!(saved["features"][0].get("file_numbers").is_none(), "{saved}");
        assert_eq!(saved["features"][1]["file_numbers"], true);
        assert_eq!(crate::format::read(&opened.to_json()).unwrap().features, opened.features);
    }
}
