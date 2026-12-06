//! Every place the adapter stops because something is not ported to scx yet.
//!
//! Each stop is one [`unported`] call naming a [`Gap`]. The numbered gaps are the rows of
//! `docs/scx-gaps.md`; the rest are the adapter's own work. To port a gap once scx ships it,
//! `grep -rn 'Gap::Name' crates/kernel-scx` lists every place; delete the variant when the last
//! one is gone, and the compiler confirms none is left.
//!
//! The router does not hand an unported operation to solidcore (unless
//! `SOLIDCRAFT_SCX_FALLBACK=1`): the step fails with `unported (<tag>): <why>`, and the kernel
//! rig tallies cases by tag.

use solidcraft_kernel_api::BackendError;

/// Who has to act for a gap to close.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Owner {
    /// scx lacks it.
    Scx,
    /// scx has it; the adapter has yet to call it.
    Wire,
    /// SolidCraft's own work: the adapter, its exporter, or the record.
    Adapter,
}

/// A missing piece, by its row in `docs/scx-gaps.md` where it has one.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Gap {
    /// 1: solidcore's screw sweep, built from its definition rather than its NURBS net.
    ScrewSweep,
    /// 4: `scx_planar::Segment` kinds: Béziers past cubic, parabola and hyperbola arcs, NURBS.
    SegmentKinds,
    /// 5: one extrude or revolve wall over a run of segments.
    WallOverRun,
    /// 6: a seam angle on `Segment::Circle`.
    CircleSeamAngle,
    /// 7: revolve options: one wall per arc, no split at an axis touch.
    RevolveOptions,
    /// 8: a planar union that keeps each segment's source (`scx_planar::boolean_with_sources`).
    PlanarUnionSources,
    /// 9: taper with the section inside its span, or a straight foot.
    TaperFromFoot,
    /// 10: the carried-face blend (`scx_blend::carried_faces`).
    CarriedFace,
    /// 11: `Blended::removed`, the asked edges a larger round consumed.
    BlendRemoved,
    /// 14: open set-back corners (`scx_blend::blend_open`).
    OpenCorners,
    /// 16: the tie rule of a two-distance chamfer's side (`scx_blend::sides_kept_along_chains`).
    ChamferSides,
    /// 18: sweep walls for every frame (orientation, rails with laws, corners by an arc).
    SweepFrames,
    /// 20: free-form path pieces.
    FreeFormPath,
    /// 21: a profile oblique to the path.
    ObliqueProfile,
    /// 22: a procedural surface written to the record by its definition, not its net.
    ProceduralDefinition,
    /// 24: the dome loft (`scx_make::loft::loft_to_point_tangent`).
    LoftToPointTangent,
    /// 25: loft sections with holes (`scx_make::loft::loft_capped_loops`).
    LoftHoles,
    /// 26: which input segments each loft wall spans (`SheetFace.sources`).
    LoftWallMap,
    /// 38: sheet tools built from curves.
    CurveSheetTools,
    /// 39: split by a non-plane surface (`scx_boolean::split` takes quadrics and NURBS now).
    SplitBySurface,
    /// 42: a trim that keeps a side.
    TrimKeep,
    /// 43: faces and edges the record splits at seams scx does not have.
    RecordSeams,
    /// scx's own refusal of this input, by its message: not yet sorted into a numbered gap.
    ScxRefuses,
    /// The exporter (scx to the record) for a curve or surface it does not write.
    Exporter,
    /// Sheets, wires and lone vertices in the exact body and the record.
    SheetsAndWires,
    /// Profiles: a case the adapter has not compared against solidcore yet.
    Profiles,
    /// Sweeps and lofts: adapter work (polyline rails, a profile away from the path's start).
    Sweeps,
    /// Splits: solidcore's sheet rules not ported to the adapter.
    Splits,
    /// Offsets and moved faces: a case the adapter does not map yet.
    Offsets,
    /// Queries the adapter does not answer for this body.
    Queries,
    /// Input solidcore refuses with its own words; the adapter does not give them yet.
    RefusalWords,
}

impl Gap {
    /// The row in `docs/scx-gaps.md`, where the gap has one.
    pub(crate) const fn number(self) -> Option<u8> {
        Some(match self {
            Self::ScrewSweep => 1,
            Self::SegmentKinds => 4,
            Self::WallOverRun => 5,
            Self::CircleSeamAngle => 6,
            Self::RevolveOptions => 7,
            Self::PlanarUnionSources => 8,
            Self::TaperFromFoot => 9,
            Self::CarriedFace => 10,
            Self::BlendRemoved => 11,
            Self::OpenCorners => 14,
            Self::ChamferSides => 16,
            Self::SweepFrames => 18,
            Self::FreeFormPath => 20,
            Self::ObliqueProfile => 21,
            Self::ProceduralDefinition => 22,
            Self::LoftToPointTangent => 24,
            Self::LoftHoles => 25,
            Self::LoftWallMap => 26,
            Self::CurveSheetTools => 38,
            Self::SplitBySurface => 39,
            Self::TrimKeep => 42,
            Self::RecordSeams => 43,
            Self::ScxRefuses
            | Self::Exporter
            | Self::SheetsAndWires
            | Self::Profiles
            | Self::Sweeps
            | Self::Splits
            | Self::Offsets
            | Self::Queries
            | Self::RefusalWords => return None,
        })
    }

    /// Who has to act (as classified with scx, 2026-12-05).
    pub(crate) const fn owner(self) -> Owner {
        match self {
            Self::ScrewSweep
            | Self::SegmentKinds
            | Self::WallOverRun
            | Self::CircleSeamAngle
            | Self::RevolveOptions
            | Self::BlendRemoved
            | Self::SweepFrames
            | Self::FreeFormPath
            | Self::ObliqueProfile
            | Self::ScxRefuses => Owner::Scx,
            Self::PlanarUnionSources
            | Self::CarriedFace
            | Self::OpenCorners
            | Self::ChamferSides
            | Self::LoftToPointTangent
            | Self::LoftHoles
            | Self::LoftWallMap
            | Self::SplitBySurface => Owner::Wire,
            Self::TaperFromFoot
            | Self::ProceduralDefinition
            | Self::CurveSheetTools
            | Self::TrimKeep
            | Self::RecordSeams
            | Self::Exporter
            | Self::SheetsAndWires
            | Self::Profiles
            | Self::Sweeps
            | Self::Splits
            | Self::Offsets
            | Self::Queries
            | Self::RefusalWords => Owner::Adapter,
        }
    }

    /// The tag an unported error carries, e.g. `scx gap 18 SweepFrames` or `adapter Exporter`.
    pub(crate) fn tag(self) -> String {
        let owner = match self.owner() {
            Owner::Scx => "scx",
            Owner::Wire => "wire",
            Owner::Adapter => "adapter",
        };
        match self.number() {
            Some(n) => format!("{owner} gap {n} {self:?}"),
            None => format!("{owner} {self:?}"),
        }
    }
}

/// The error for an operation the adapter stops at `gap`: `why` says what it needed.
pub(crate) fn unported(gap: Gap, why: impl std::fmt::Display) -> BackendError {
    BackendError::Unported { gap: gap.tag(), why: why.to_string() }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn tags_name_the_row_and_the_owner() {
        assert_eq!(Gap::SweepFrames.tag(), "scx gap 18 SweepFrames");
        assert_eq!(Gap::LoftHoles.tag(), "wire gap 25 LoftHoles");
        assert_eq!(Gap::Exporter.tag(), "adapter Exporter");
        let e = unported(Gap::ScrewSweep, "a thread");
        assert_eq!(e.to_string(), "unported (scx gap 1 ScrewSweep): a thread");
    }
}
