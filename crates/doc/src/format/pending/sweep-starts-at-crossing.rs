//! A Sweep made since begins a closed path where it crosses the profile's plane nearest the profile,
//! and leaves that plane, whichever curve the path is listed from and whichever way round; it is saved
//! with `starts_at_crossing`. A sweep without the field, so every one the last release saved, begins
//! the path as it did, and takes the new start only where the old one gives no body, so no saved shape
//! changes. An edit keeps the rule. Older designs need no step: the field missing says it. The last
//! release opens a design with this change with a warning about the newer format, keeps the field it
//! cannot read when saving, and begins the path in its own way.
