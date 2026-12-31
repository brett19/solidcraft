//! Which way a Boundary Surface through a curve network faces, as its step saves it (behaviour
//! decision 287). Another kernel, or an edge stored the other way round after an edit, would else
//! turn the sheet over, and with it every offset and thicken made from it. The side is said by the
//! curves ([`kernel::NetworkSide`]), so it holds wherever they go.

use serde::{Deserialize, Deserializer, Serialize, Serializer};
use serde_json::{Value, json};
use solidcraft_kernel as kernel;
use solidcraft_values::Vec3;

use crate::FeatureKind;

/// The side a Boundary Surface saves ([`FeatureKind::SurfaceNetwork`]'s `side`).
#[derive(Clone, Debug, PartialEq)]
pub enum NetworkSide {
    /// A new step, or one given other curves: the side it is first built with is saved after it.
    Open,
    /// The side, by the curves.
    Said(kernel::NetworkSide),
    /// What the file says is no side: kept as it is, and the step says so, until it is edited.
    Unreadable(Value),
}

impl NetworkSide {
    /// The side, where one is said.
    pub fn said(&self) -> Option<kernel::NetworkSide> {
        if let NetworkSide::Said(side) = self { Some(*side) } else { None }
    }

    fn read(v: Value) -> NetworkSide {
        if v == "open" {
            return NetworkSide::Open;
        }
        let with = match v.get("faces").and_then(Value::as_str) {
            Some("with") => Some(true),
            Some("against") => Some(false),
            _ => None,
        };
        let runs = match v.get("runs") {
            None => Some(None),
            Some(way) => <[f64; 3]>::deserialize(way).ok().map(Vec3::from).filter(|way| way.is_finite() && *way != Vec3::ZERO).map(Some),
        };
        let of = match (v.get("of").and_then(Value::as_str), runs) {
            (Some("crossing"), Some(None)) => Some(kernel::SideOf::Crossing),
            (Some("first_curve"), Some(runs)) => Some(kernel::SideOf::Along { runs }),
            _ => None,
        };
        match (of, with) {
            (Some(of), Some(with)) => NetworkSide::Said(kernel::NetworkSide { of, with }),
            _ => NetworkSide::Unreadable(v),
        }
    }
}

impl Serialize for NetworkSide {
    fn serialize<S: Serializer>(&self, s: S) -> std::result::Result<S::Ok, S::Error> {
        let said = match self {
            NetworkSide::Open => json!("open"),
            NetworkSide::Unreadable(v) => v.clone(),
            NetworkSide::Said(side) => {
                let faces = if side.with { "with" } else { "against" };
                match side.of {
                    kernel::SideOf::Crossing => json!({"of": "crossing", "faces": faces}),
                    kernel::SideOf::Along { runs: None } => json!({"of": "first_curve", "faces": faces}),
                    kernel::SideOf::Along { runs: Some(w) } => json!({"of": "first_curve", "faces": faces, "runs": [w.x, w.y, w.z]}),
                }
            }
        };
        said.serialize(s)
    }
}

/// A saved side, whatever the file holds there: a design never fails to open for it.
pub(crate) fn read_side<'de, D: Deserializer<'de>>(d: D) -> std::result::Result<Option<NetworkSide>, D::Error> {
    Ok(match Value::deserialize(d)? {
        Value::Null => None,
        v => Some(NetworkSide::read(v)),
    })
}

/// The side the step `kind` saves: `None` for another kind, and for a surface joined to a body,
/// which faces as that body does.
pub fn network_side_of(kind: &FeatureKind) -> Option<&Option<NetworkSide>> {
    match kind {
        FeatureKind::SurfaceNetwork { operation: crate::Operation::NewBody, side, .. } => Some(side),
        _ => None,
    }
}

/// [`network_side_of`], to change.
pub fn network_side_mut(kind: &mut FeatureKind) -> Option<&mut Option<NetworkSide>> {
    match kind {
        FeatureKind::SurfaceNetwork { operation: crate::Operation::NewBody, side, .. } => Some(side),
        _ => None,
    }
}

/// The side the edited step `new` starts from. With the curves `old` had, the one `old` saved:
/// crossing curves only listed the other way round keep the sheet as it faces, so their side is
/// said the other way round. With other curves it is open, and worked out anew, as is one that could
/// not be read.
pub fn keep_network_side(old: &FeatureKind, new: &mut FeatureKind) {
    let (FeatureKind::SurfaceNetwork { u: u0, v: v0, side: was, operation: made, .. }, FeatureKind::SurfaceNetwork { u, v, side, .. }) = (old, new)
    else {
        return;
    };
    if *made != crate::Operation::NewBody || matches!(was, Some(NetworkSide::Unreadable(_))) {
        *side = Some(NetworkSide::Open);
        return;
    }
    let same = |a: &[crate::NetworkCurve], b: &[crate::NetworkCurve]| a.len() == b.len() && a.iter().zip(b).all(|(a, b)| same_curve(a, b));
    let back =
        |a: &[crate::NetworkCurve], b: &[crate::NetworkCurve]| a.len() == b.len() && a.iter().zip(b.iter().rev()).all(|(a, b)| same_curve(a, b));
    let turns = |a: &[crate::NetworkCurve], b: &[crate::NetworkCurve]| if same(a, b) { Some(false) } else { back(a, b).then_some(true) };
    // The two directions given in each other's place turn it once more.
    let turned = match (turns(u0, u), turns(v0, v), turns(u0, v), turns(v0, u)) {
        (Some(a), Some(b), ..) => Some(a != b),
        (.., Some(a), Some(b)) => Some(a == b),
        _ => None,
    };
    let crossing = matches!(was, Some(NetworkSide::Said(kernel::NetworkSide { of: kernel::SideOf::Crossing, .. })));
    *side = match (turned, was) {
        (Some(false), _) if same(u0, u) && same(v0, v) => was.clone(),
        (Some(turned), Some(NetworkSide::Said(side))) if crossing => Some(NetworkSide::Said(if turned { side.turned() } else { *side })),
        _ => Some(NetworkSide::Open),
    };
}

/// Whether `a` and `b` are one curve; how the surface leaves it does not count.
fn same_curve(a: &crate::NetworkCurve, b: &crate::NetworkCurve) -> bool {
    (&a.sketch, &a.curves, &a.body, &a.edges, &a.point) == (&b.sketch, &b.curves, &b.body, &b.edges, &b.point)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_side_is_saved_as_it_was_read_and_nothing_there_stops_an_open() {
        for (saved, said) in [
            (json!("open"), false),
            (json!({"of": "crossing", "faces": "with"}), true),
            (json!({"of": "first_curve", "faces": "against"}), true),
            (json!({"of": "first_curve", "faces": "with", "runs": [0.0, -3.5, 1.0]}), true),
            (json!({"of": "first_curve", "faces": "with", "runs": [0.0, 0.0, 0.0]}), false),
            (json!({"of": "crossing", "faces": "up"}), false),
            (json!(7), false),
        ] {
            let side = read_side(saved.clone()).unwrap().unwrap();
            assert_eq!(side.said().is_some(), said, "{saved}");
            assert_eq!(serde_json::to_value(&side).unwrap(), saved);
        }
        assert_eq!(read_side(Value::Null).unwrap(), None);
    }

    fn at(x: f64) -> crate::NetworkCurve {
        serde_json::from_value(json!({"point": [x, 0.0, 0.0]})).unwrap()
    }

    fn net(u: &[f64], v: &[f64], side: Option<NetworkSide>) -> FeatureKind {
        let list = |of: &[f64]| of.iter().map(|x| at(*x)).collect();
        FeatureKind::SurfaceNetwork { u: list(u), v: list(v), operation: crate::Operation::NewBody, omit_construction: true, side }
    }

    /// The same crossing curves keep the side whichever way they are listed; other curves, or
    /// curves of one direction listed otherwise, are asked anew.
    #[test]
    fn an_edit_keeps_the_side_of_the_curves_it_keeps() {
        let crossing = |with| Some(NetworkSide::Said(kernel::NetworkSide { of: kernel::SideOf::Crossing, with }));
        let after = |old: FeatureKind, u: &[f64], v: &[f64]| {
            let mut new = net(u, v, None);
            keep_network_side(&old, &mut new);
            network_side_of(&new).unwrap().clone()
        };
        let old = || net(&[1.0, 2.0], &[3.0, 4.0], crossing(true));
        assert_eq!(after(old(), &[1.0, 2.0], &[3.0, 4.0]), crossing(true));
        assert_eq!(after(old(), &[2.0, 1.0], &[3.0, 4.0]), crossing(false));
        assert_eq!(after(old(), &[2.0, 1.0], &[4.0, 3.0]), crossing(true));
        assert_eq!(after(old(), &[3.0, 4.0], &[1.0, 2.0]), crossing(false));
        assert_eq!(after(old(), &[3.0, 4.0], &[2.0, 1.0]), crossing(true));
        assert_eq!(after(old(), &[1.0, 5.0], &[3.0, 4.0]), Some(NetworkSide::Open));
        let along = Some(NetworkSide::Said(kernel::NetworkSide { of: kernel::SideOf::Along { runs: None }, with: true }));
        assert_eq!(after(net(&[1.0, 2.0], &[], along.clone()), &[1.0, 2.0], &[]), along);
        assert_eq!(after(net(&[1.0, 2.0], &[], along), &[2.0, 1.0], &[]), Some(NetworkSide::Open));
        // One that could not be read is saved anew by an edit.
        let unreadable = Some(NetworkSide::Unreadable(json!(7)));
        assert_eq!(after(net(&[1.0, 2.0], &[3.0, 4.0], unreadable), &[1.0, 2.0], &[3.0, 4.0]), Some(NetworkSide::Open));
        // An older step has none, and none is made up for it.
        assert_eq!(after(net(&[1.0, 2.0], &[3.0, 4.0], None), &[1.0, 2.0], &[3.0, 4.0]), None);
    }
}
