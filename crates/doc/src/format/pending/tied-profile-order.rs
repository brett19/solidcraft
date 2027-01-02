//! A mark alone, with nothing to rewrite. Test builds on scx from 2026-12-17 to APP-196 listed
//! profiles of one area in the order their loops are found, and recorded this name:
//! `tied-profiles-largest-first.rs` follows their picks. It must stay, since designs say it.
//!
//! Until round 60 a step here also rewrote the picks by place of designs of format 88 and older,
//! whose areas were summed about the sketch's origin (#29898). Main does that itself since #16276, as
//! the design is read ([`crate::old_profile_places`]): done twice, two halves of a circle changed
//! places and changed back.
