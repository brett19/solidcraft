//! A body an Import feature keeps as a record (a body frozen by Remove History, a linked design's) is
//! scx's text record, `bodies[].scx`, in place of solidcore's JSON record `bodies[].brep`. Older
//! designs keep their `brep`, which is still read, and need no rewrite. The last release doesn't know
//! the field: it warns about the newer format number, doesn't read the feature, names it, and keeps it
//! as it is, with its record, when the design is saved. What goes with the record is in
//! `frozen-record-writer.rs`.
