//! Every place the adapter stops because something is missing: scx lacks it, or this code
//! doesn't call it yet.
//!
//! Each stop is one [`unported`] call naming a [`Gap`], whose doc says what is missing. To close
//! one, `grep -rn 'Gap::Name' crates/kernel` lists every place; delete the variant when the last
//! one is gone, and the compiler confirms none is left.
//!
//! There is no fallback: the step fails with `unported (<name>): <why>`. A person reads both
//! ([`Gap::name`]), so neither holds a row or an issue number.

use solidcraft_kernel_api::BackendError;

/// A missing piece.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Gap {
    /// A revolve whose profile touches the axis partway along a segment: scx builds two walls
    /// there, and they are not mapped to the one segment yet.
    RevolveOptions,
    /// A tapered extrusion whose profile lies inside or outside its span: scx takes the profile as
    /// the section at the span's start.
    TaperFromFoot,
    /// A round or chamfer carried on past the flat face it rolls on, along a closed loop of edges
    /// or on a body another kernel holds: scx measures the slab for one straight edge
    /// (`scx_blend::carried_faces`).
    CarriedFace,
    /// A round with set-back corners on a body another kernel holds, or where an edge at the
    /// corner is not rounded.
    OpenCorners,
    /// Which face takes a chamfer's first distance where both lean alike.
    ChamferSides,
    /// A sweep with rails and also a twist, an end scale or an orientation: scx takes either
    /// (`scx_make::PathFrame`).
    SweepFrames,
    /// A loft along a centerline with a spline in it: `scx_make::loft::Centerline` takes one, and
    /// this code doesn't pass it yet.
    FreeFormPath,
    /// A sweep whose profile scx does not place on the path (tilted, or away from its start).
    ObliqueProfile,
    /// A loft through sections with holes, asked through the kernel interface: SolidCraft's own
    /// loft builds it (`crate::build::loft_regions`).
    LoftHoles,
    /// A cut along curves whose sheet is not made, a projected curve continued past a face that is
    /// not flat, and a loft leaving edges that run along several faces.
    CurveSheetTools,
    /// A trim asked through the kernel interface: SolidCraft's own trim builds it
    /// (`crate::surface_trim`).
    TrimKeep,
    /// scx's own refusal of this input, with its message.
    ScxRefuses,
    /// Bodies of sheets, wires and lone vertices where only solids are handled.
    SheetsAndWires,
    /// A profile that is not handled here.
    Profiles,
    /// A sweep or loft that is not handled here.
    Sweeps,
    /// An offset or a moved face that is not handled here.
    Offsets,
    /// A question about a body that is not answered here.
    Queries,
    /// A size the old kernel refused in its own words, which are not given yet.
    RefusalWords,
    /// A helper scx does not have, or that is not called yet.
    Helper,
    /// A surface replaced by a skin face on a base wall: scx gives no contacts of the form's walls.
    FormWallContacts,
    /// Tolerances and notes read back from a STEP file: scx-step reads them, but the import keeps
    /// no edge or vertex of the file to put them on. (Writing them is done.)
    StepPmi,
    /// Surface Offset across a sharp edge with the corners extended: `scx_offset::offset_sheets`
    /// moves each face on its own.
    JoinedSheetOffset,
}

impl Gap {
    /// What is missing, in the words a person reads in the message.
    pub(crate) const fn name(self) -> &'static str {
        match self {
            Self::RevolveOptions => "revolve touching its axis",
            Self::TaperFromFoot => "taper off its profile",
            Self::CarriedFace => "blend past its face",
            Self::OpenCorners => "set-back corners",
            Self::ChamferSides => "chamfer sides",
            Self::SweepFrames => "sweep with rails and a twist",
            Self::FreeFormPath => "spline centerline",
            Self::ObliqueProfile => "profile off its path",
            Self::LoftHoles => "loft with holes",
            Self::CurveSheetTools => "cut along curves",
            Self::TrimKeep => "trim",
            Self::ScxRefuses => "refused by scx",
            Self::SheetsAndWires => "sheets and wires",
            Self::Profiles => "profile",
            Self::Sweeps => "sweep or loft",
            Self::Offsets => "offset",
            Self::Queries => "measuring",
            Self::RefusalWords => "size",
            Self::Helper => "missing helper",
            Self::FormWallContacts => "replaced surface",
            Self::StepPmi => "STEP annotations",
            Self::JoinedSheetOffset => "joined surface offset",
        }
    }
}

/// The error for an operation the adapter stops at `gap`: `why` says what it needed.
pub(crate) fn unported(gap: Gap, why: impl std::fmt::Display) -> BackendError {
    BackendError::Unported { gap: gap.name().to_owned(), why: why.to_string() }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_message_names_what_is_missing() {
        assert_eq!(unported(Gap::RevolveOptions, "two walls").to_string(), "unported (revolve touching its axis): two walls");
        assert_eq!(unported(Gap::ScxRefuses, "a roll-on piece").to_string(), "unported (refused by scx): a roll-on piece");
    }
}
