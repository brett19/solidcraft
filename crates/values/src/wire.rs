//! SolidCraft's wire forms for scx-num's value types (docs/scx-value-types.md).
//!
//! scx-num has no serde, and how SolidCraft saves a value is SolidCraft's format, not scx's. A
//! saved field names its form with `serde_with`'s `serde_as`, which reaches through `Option`,
//! `Vec`, tuples, maps and enum variants:
//!
//! ```ignore
//! #[serde_with::serde_as]
//! #[derive(Serialize, Deserialize)]
//! struct Hole {
//!     #[serde_as(as = "Arr")]
//!     centre: Point3,
//!     #[serde_as(as = "Option<Vec<Arr>>")]
//!     path: Option<Vec<Point3>>,
//! }
//! ```
//!
//! A field without one does not compile, since scx's types have no `Serialize`, so no value
//! changes form unnoticed.

use std::borrow::Cow;

use schemars::{JsonSchema, Schema, SchemaGenerator};
use scx_num::vector2d::{Point2, Vec2};
use scx_num::vector3d::{Point3, UnitVec3, Vec3};
use serde::de::Error as _;
use serde::{Deserialize, Deserializer, Serialize, Serializer};
use serde_with::schemars_1::JsonSchemaAs;
use serde_with::{DeserializeAs, SerializeAs};

/// A point or vector as the array of its coordinates, `[x, y]` or `[x, y, z]`: the form
/// `cad_values` saves (`#[serde(from/into = "[f64; N]")]`), so saved designs read unchanged.
///
/// A [`UnitVec3`] saves as its three components and reads back to the bit through
/// [`UnitVec3::checked`]; a value that is not finite and unit is an error, not a direction.
pub struct Arr;

macro_rules! arr {
    ($ty:ty, $n:literal, |$v:ident| $to:expr, |$a:ident| $from:expr) => {
        impl SerializeAs<$ty> for Arr {
            fn serialize_as<S: Serializer>($v: &$ty, s: S) -> Result<S::Ok, S::Error> {
                let a: [f64; $n] = $to;
                a.serialize(s)
            }
        }

        impl<'de> DeserializeAs<'de, $ty> for Arr {
            fn deserialize_as<D: Deserializer<'de>>(d: D) -> Result<$ty, D::Error> {
                let $a = <[f64; $n]>::deserialize(d)?;
                $from
            }
        }

        impl JsonSchemaAs<$ty> for Arr {
            fn inline_schema() -> bool {
                true
            }

            fn schema_name() -> Cow<'static, str> {
                <[f64; $n]>::schema_name()
            }

            fn schema_id() -> Cow<'static, str> {
                <[f64; $n]>::schema_id()
            }

            fn json_schema(generator: &mut SchemaGenerator) -> Schema {
                <[f64; $n]>::json_schema(generator)
            }
        }
    };
}

arr!(Vec2, 2, |v| [v.x, v.y], |a| Ok(Vec2::new(a[0], a[1])));
arr!(Point2, 2, |v| [v.x, v.y], |a| Ok(Point2::new(a[0], a[1])));
arr!(Vec3, 3, |v| [v.x, v.y, v.z], |a| Ok(Vec3::new(a[0], a[1], a[2])));
arr!(Point3, 3, |v| [v.x, v.y, v.z], |a| Ok(Point3::new(a[0], a[1], a[2])));
// Today's types, in the same form, so saved fields can name their form before the switch to
// scx-num's types (docs/scx-value-types.md, "Order"). Removed at the switch.
arr!(cad_values::Vec2, 2, |v| [v.x, v.y], |a| Ok(cad_values::Vec2::new(a[0], a[1])));
arr!(cad_values::Vec3, 3, |v| [v.x, v.y, v.z], |a| Ok(cad_values::Vec3::new(a[0], a[1], a[2])));
arr!(UnitVec3, 3, |v| [v.x, v.y, v.z], |a| {
    UnitVec3::checked(Vec3::new(a[0], a[1], a[2])).ok_or_else(|| D::Error::custom("a direction must be finite and of unit length"))
});

#[cfg(test)]
mod tests {
    use super::*;
    use serde_with::serde_as;

    /// The same fields as SolidCraft saves them today, in `cad_values`'s types.
    #[derive(Serialize, Deserialize, Debug, PartialEq)]
    struct Old {
        at: cad_values::Vec3,
        uv: cad_values::Vec2,
        path: Option<Vec<cad_values::Vec3>>,
        edges: Vec<(cad_values::Vec3, cad_values::Vec3)>,
        axis: cad_values::Vec3,
    }

    /// The same fields in scx's types, written through [`Arr`].
    #[serde_as]
    #[derive(Serialize, Deserialize, Debug, PartialEq, JsonSchema)]
    struct New {
        #[serde_as(as = "Arr")]
        at: Point3,
        #[serde_as(as = "Arr")]
        uv: Point2,
        #[serde_as(as = "Option<Vec<Arr>>")]
        path: Option<Vec<Point3>>,
        #[serde_as(as = "Vec<(Arr, Arr)>")]
        edges: Vec<(Vec3, Vec3)>,
        #[serde_as(as = "Arr")]
        axis: UnitVec3,
    }

    fn old() -> Old {
        let v = cad_values::Vec3::new;
        Old {
            at: v(1.5, -0.0, 1e-300),
            uv: cad_values::Vec2::new(0.1, 0.2),
            path: Some(vec![v(0.1, 0.2, 0.3), v(f64::MAX, f64::MIN_POSITIVE, -2.5)]),
            edges: vec![(v(0.0, 0.0, 0.0), v(1.0 / 3.0, 2.0 / 3.0, 1.0))],
            axis: v(0.6, 0.0, 0.8),
        }
    }

    fn new() -> Option<New> {
        Some(New {
            at: Point3::new(1.5, -0.0, 1e-300),
            uv: Point2::new(0.1, 0.2),
            path: Some(vec![Point3::new(0.1, 0.2, 0.3), Point3::new(f64::MAX, f64::MIN_POSITIVE, -2.5)]),
            edges: vec![(Vec3::new(0.0, 0.0, 0.0), Vec3::new(1.0 / 3.0, 2.0 / 3.0, 1.0))],
            axis: UnitVec3::checked(Vec3::new(0.6, 0.0, 0.8))?,
        })
    }

    #[test]
    fn scx_values_save_as_cad_values_do() {
        let new = new().expect("0.6, 0, 0.8 is unit");
        let old_json = serde_json::to_string(&old()).expect("old saves");
        assert_eq!(serde_json::to_string(&new).expect("new saves"), old_json);
        let read: New = serde_json::from_str(&old_json).expect("an old save reads");
        assert_eq!(read, new);
        let bits = |p: Point3| [p.x.to_bits(), p.y.to_bits(), p.z.to_bits()];
        assert_eq!(bits(read.at), bits(new.at), "to the bit, -0 included");
    }

    #[test]
    fn a_saved_direction_must_be_unit() {
        let json = serde_json::to_string(&old()).expect("old saves").replace("[0.6,0.0,0.8]", "[0.0,0.0,0.0]");
        let err = serde_json::from_str::<New>(&json).expect_err("a zero direction is refused");
        assert!(err.to_string().contains("unit length"), "{err}");
    }

    #[test]
    fn schemas_show_the_arrays() {
        let schema = serde_json::to_value(schemars::schema_for!(New)).expect("schema");
        let at = &schema["properties"]["at"];
        assert_eq!(at["type"], "array", "{schema}");
        assert_eq!(at["minItems"], 3, "{schema}");
        assert_eq!(schema["properties"]["path"]["type"], serde_json::json!(["array", "null"]), "{schema}");
    }
}
