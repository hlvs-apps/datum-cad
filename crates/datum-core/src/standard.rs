//! Constructing norm-referenced [`StandardPart`]s from the cited data tables.
//!
//! This module is the bridge between the pure norm DATA ([`crate::norms`]) and
//! the durable standard-part MODEL ([`crate::ir::StandardPart`]). Given a parsed
//! designation, each factory here looks the dimensions up in the cited tables and
//! assembles a [`StandardPart`] carrying:
//!
//!  - a [`Process::Purchased`] marker (a standard part is BOUGHT, not made — it
//!    has no fabrication process),
//!  - the parsed nominal dimensions (key → mm, deterministic),
//!  - the MOUNTING interfaces — what the part PROVIDES and what it REQUIRES of the
//!    mating (made) part: the complement / negative geometry a made part must
//!    carry (a clearance hole, a shaft seat, a housing bore),
//!  - a simplified collision ENVELOPE ([`Envelope`]) — NOT a fabrication model.
//!
//! A factory returns a localized [`BuildError`] (an "unknown designation" /
//! "non-standard length") rather than a panic when the designation is outside the
//! modeled subset, so the evaluator can surface a clean compile diagnostic.
//!
//! The surface builders `cap_screw`, `hex_nut`, `plain_washer`, and `ball_bearing`
//! expose these factories through the evaluator.

use std::collections::BTreeMap;

use crate::ir::{
    Envelope, FitSymbol, MountingInterface, Process, Signature, StandardPart, StandardPartKind,
};
use crate::norms;
use crate::span::Span;
use crate::units::Quantity;

/// A reason a standard part could not be built from a designation. Carried back
/// to the evaluator, which turns it into a localized compile diagnostic (never a
/// panic). Deliberately small and `String`-described so the surface phase can
/// render it directly.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct BuildError {
    /// A human-readable description of why the part could not be built (e.g.
    /// `cap screw size M7 is not in the modeled ISO 4762 subset`).
    pub message: String,
}

impl BuildError {
    fn new(message: impl Into<String>) -> Self {
        BuildError {
            message: message.into(),
        }
    }
}

impl std::fmt::Display for BuildError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(&self.message)
    }
}

impl std::error::Error for BuildError {}

/// The clearance-hole fit class a cap screw REQUIRES of its made mate. A
/// `medium` clearance hole per the ISO 273 series sits around `H12`/`H13`; we
/// model it as a loose `H12` bore at the nominal diameter — enough for the
/// mounting requirement to read as a `Bore` the assembly check can consume.
const CLEARANCE_HOLE_FIT: &str = "H12";

/// The shaft-seat fit a deep-groove ball bearing REQUIRES of the shaft (the
/// inner ring is mounted with a light interference / transition fit; `k6` is the
/// common rotating-inner-ring recommendation). Modeled as a `Shaft` at the bore
/// diameter.
const BEARING_SHAFT_FIT: &str = "k6";

/// The housing-bore fit a deep-groove ball bearing REQUIRES of the housing (the
/// outer ring sits in an `H7` bore for a stationary outer ring). Modeled as a
/// `Bore` at the outer diameter.
const BEARING_HOUSING_FIT: &str = "H7";

/// Build an ISO 4762 hexagon socket head cap screw [`StandardPart`] from a metric
/// designation with a length (e.g. `M8x20`), at the given source `span`.
///
/// The screw PROVIDES a `clamp` and REQUIRES a `clearance_hole` (a loose `Bore`
/// at the nominal diameter) in the made part. Its envelope is a coarse two-segment
/// stack (shank cylinder + head cylinder) — explicitly NOT a thread.
///
/// Errors (never panics) when the size is outside the modeled M2..M12 subset, the
/// designation carries no length, or the length is not a listed standard length.
pub fn cap_screw(designation: &str, span: Span) -> Result<StandardPart, BuildError> {
    let thread = norms::parse_metric_thread(designation).ok_or_else(|| {
        BuildError::new(format!(
            "`{designation}` is not a valid metric cap-screw designation (expected e.g. `M8x20`)"
        ))
    })?;
    let length = thread.length.ok_or_else(|| {
        BuildError::new(format!(
            "cap screw `{designation}` has no length; a cap screw needs a length (e.g. `M8x20`)"
        ))
    })?;
    let cs = norms::cap_screw(thread.nominal).ok_or_else(|| {
        BuildError::new(format!(
            "cap screw size {} is not in the modeled ISO 4762 subset (M2..M12)",
            thread.size_designation()
        ))
    })?;
    if !norms::is_standard_cap_screw_length(thread.nominal, length) {
        return Err(BuildError::new(format!(
            "{}x{} is not a standard ISO 4762 length for {}",
            thread.size_designation(),
            crate::ir::format_value(length),
            thread.size_designation()
        )));
    }

    let mut dimensions = BTreeMap::new();
    dimensions.insert("nominal".to_string(), Quantity::mm(cs.nominal));
    dimensions.insert("length".to_string(), Quantity::mm(length));
    dimensions.insert("head_diameter".to_string(), Quantity::mm(cs.head_diameter));
    dimensions.insert("head_height".to_string(), Quantity::mm(cs.head_height));
    dimensions.insert("key_size".to_string(), Quantity::mm(cs.key_size));
    dimensions.insert("pitch".to_string(), Quantity::mm(cs.pitch));

    // A cap screw PROVIDES a clamp and REQUIRES a clearance hole at the nominal
    // diameter (a loose-fit bore) in the made part.
    let mounting = vec![
        MountingInterface::provides("clamp", empty_signature("Clamp")),
        MountingInterface::requires(
            "clearance_hole",
            Signature::Bore {
                d: Quantity::mm(cs.nominal),
                fit: FitSymbol::new(CLEARANCE_HOLE_FIT),
            },
        ),
    ];

    // Envelope: shank cylinder (nominal × length) then the head cylinder on top.
    let envelope = Envelope::StackedCylinders {
        segments: vec![
            (Quantity::mm(cs.nominal), Quantity::mm(length)),
            (Quantity::mm(cs.head_diameter), Quantity::mm(cs.head_height)),
        ],
    };

    Ok(StandardPart {
        designation: canonical_screw_designation(&thread.size_designation(), length),
        kind: StandardPartKind::CapScrew,
        process: purchased(StandardPartKind::CapScrew),
        dimensions,
        mounting,
        envelope,
        span,
    })
}

/// Build an ISO 7089 plain washer for a metric screw, with its annular envelope.
pub fn plain_washer(designation: &str, span: Span) -> Result<StandardPart, BuildError> {
    let size = norms::parse_metric_thread(designation)
        .filter(|t| t.length.is_none())
        .ok_or_else(|| {
            BuildError::new(format!(
                "plain washer needs a bare metric size, found `{designation}`"
            ))
        })?;
    let (bore, outer, thickness) = norms::plain_washer(size.nominal).ok_or_else(|| {
        BuildError::new(format!(
            "plain washer size {designation} is outside the modeled ISO 7089 subset"
        ))
    })?;
    let dimensions = BTreeMap::from([
        ("nominal".into(), Quantity::mm(size.nominal)),
        ("bore".into(), Quantity::mm(bore)),
        ("outer_diameter".into(), Quantity::mm(outer)),
        ("thickness".into(), Quantity::mm(thickness)),
    ]);
    Ok(StandardPart {
        designation: size.size_designation(),
        kind: StandardPartKind::PlainWasher,
        process: purchased(StandardPartKind::PlainWasher),
        dimensions,
        mounting: vec![MountingInterface::provides(
            "bearing_face",
            empty_signature("BearingFace"),
        )],
        envelope: Envelope::AnnularRing {
            outer_diameter: Quantity::mm(outer),
            bore: Quantity::mm(bore),
            width: Quantity::mm(thickness),
        },
        span,
    })
}

/// Build an ISO 4032 hexagon nut [`StandardPart`] from a bare metric size
/// designation (e.g. `M8`), at the given source `span`.
///
/// The nut PROVIDES a `thread` engagement and REQUIRES a `threaded_shank` of the
/// nominal diameter from its mate (the screw it runs on). Its envelope is a
/// conservative cylinder of the across-CORNERS diameter over the nut thickness —
/// a coarse outer bound on the true hex prism.
///
/// Errors (never panics) when the size is outside the modeled M2..M12 subset, or
/// a length was supplied (a nut has no length).
pub fn hex_nut(designation: &str, span: Span) -> Result<StandardPart, BuildError> {
    let thread = norms::parse_metric_thread(designation).ok_or_else(|| {
        BuildError::new(format!(
            "`{designation}` is not a valid metric nut designation (expected e.g. `M8`)"
        ))
    })?;
    if thread.length.is_some() {
        return Err(BuildError::new(format!(
            "hex nut `{designation}` must not carry a length (a nut has no length); use e.g. `M8`"
        )));
    }
    let nut = norms::hex_nut(thread.nominal).ok_or_else(|| {
        BuildError::new(format!(
            "hex nut size {} is not in the modeled ISO 4032 subset (M2..M12)",
            thread.size_designation()
        ))
    })?;

    let mut dimensions = BTreeMap::new();
    dimensions.insert("nominal".to_string(), Quantity::mm(nut.nominal));
    dimensions.insert(
        "width_across_flats".to_string(),
        Quantity::mm(nut.width_across_flats),
    );
    dimensions.insert("thickness".to_string(), Quantity::mm(nut.thickness));
    dimensions.insert("pitch".to_string(), Quantity::mm(nut.pitch));

    // A nut PROVIDES thread engagement and REQUIRES a threaded shank at the
    // nominal diameter (its mate is the screw it runs on).
    //
    // The thread engagement is modeled as a `Generic` `ThreadEngagement` carrying
    // its nominal diameter and pitch — NOT a `Shaft { d, fit }`. A thread tolerance
    // class (ISO 965, e.g. `6g`) is a DIFFERENT tolerance system from the ISO 286
    // hole/shaft press-fit classes that `FitSymbol` (and `fit.rs`'s arithmetic)
    // model. Carrying a thread class in the press-fit-shaped `Shaft`+`FitSymbol`
    // slot would let a later assembly/fit-discharge pass mis-apply ISO 286 tables
    // to it. Reserving `Shaft`/`Bore`+`FitSymbol` for genuine press-fits (the
    // bearing seats, the screw clearance hole) keeps the two tolerance systems from
    // colliding (see the M3 review's forward-compatibility note).
    let mounting = vec![
        MountingInterface::provides("thread", empty_signature("Thread")),
        MountingInterface::requires(
            "threaded_shank",
            Signature::Generic {
                struct_name: "ThreadEngagement".to_string(),
                fields: thread_engagement_fields(nut.nominal, nut.pitch),
            },
        ),
    ];

    // Envelope: a CONSERVATIVE cylinder of the across-corners diameter over the
    // nut thickness — a coarse outer bound on the true hex prism (we do not model
    // the hex; the cylinder is intentionally larger so collision checks stay safe).
    let envelope = Envelope::Cylinder {
        diameter: Quantity::mm(nut.width_across_corners()),
        height: Quantity::mm(nut.thickness),
    };

    Ok(StandardPart {
        designation: thread.size_designation(),
        kind: StandardPartKind::HexNut,
        process: purchased(StandardPartKind::HexNut),
        dimensions,
        mounting,
        envelope,
        span,
    })
}

/// Build a deep-groove ball bearing [`StandardPart`] from a catalog designation
/// (e.g. `608`), at the given source `span`.
///
/// The bearing PROVIDES `rotation` and REQUIRES a `shaft_seat` of diameter `d`
/// (a `Shaft`) and a `housing_bore` of diameter `D` (a `Bore`) over its width
/// `B`. Its envelope is an annular ring (outer cylinder minus bore over the
/// width) — NOT rolling elements.
///
/// Errors (never panics) when the designation is outside the modeled subset.
pub fn ball_bearing(designation: &str, span: Span) -> Result<StandardPart, BuildError> {
    let b = norms::ball_bearing(designation).ok_or_else(|| {
        BuildError::new(format!(
            "ball bearing `{designation}` is not in the modeled ISO 15 / DIN 625 subset"
        ))
    })?;

    let mut dimensions = BTreeMap::new();
    dimensions.insert("bore".to_string(), Quantity::mm(b.bore));
    dimensions.insert("outer_diameter".to_string(), Quantity::mm(b.outer_diameter));
    dimensions.insert("width".to_string(), Quantity::mm(b.width));

    // A bearing PROVIDES rotation and REQUIRES a shaft seat (d) + a housing bore
    // (D) of the made parts it sits between.
    let mounting = vec![
        MountingInterface::provides("rotation", empty_signature("Rotation")),
        MountingInterface::requires(
            "shaft_seat",
            Signature::Shaft {
                d: Quantity::mm(b.bore),
                fit: FitSymbol::new(BEARING_SHAFT_FIT),
            },
        ),
        MountingInterface::requires(
            "housing_bore",
            Signature::Bore {
                d: Quantity::mm(b.outer_diameter),
                fit: FitSymbol::new(BEARING_HOUSING_FIT),
            },
        ),
    ];

    let envelope = Envelope::AnnularRing {
        outer_diameter: Quantity::mm(b.outer_diameter),
        bore: Quantity::mm(b.bore),
        width: Quantity::mm(b.width),
    };

    Ok(StandardPart {
        designation: b.designation.to_string(),
        kind: StandardPartKind::BallBearing,
        process: purchased(StandardPartKind::BallBearing),
        dimensions,
        mounting,
        envelope,
        span,
    })
}

// -- small shared helpers ---------------------------------------------------

/// The [`Process::Purchased`] marker for a standard-part kind, citing its norm.
fn purchased(kind: StandardPartKind) -> Process {
    Process::Purchased {
        norm: kind.norm_reference().to_string(),
    }
}

/// A featureless [`Signature::Generic`] (no dimensioned fields) for a mounting
/// role that is a capability rather than a dimensioned mating feature (a `clamp`,
/// a `thread`, `rotation`).
fn empty_signature(name: &str) -> Signature {
    Signature::Generic {
        struct_name: name.to_string(),
        fields: BTreeMap::new(),
    }
}

/// The dimensioned fields of a `ThreadEngagement` mounting requirement: the
/// `nominal` thread diameter and coarse `pitch` (both mm). A thread engagement is
/// a CAPABILITY-plus-DIMENSION mating feature, distinct from an ISO 286 press-fit;
/// it deliberately carries no [`FitSymbol`] so a later fit-discharge pass cannot
/// mistake an ISO 965 thread class for an ISO 286 shaft deviation.
fn thread_engagement_fields(nominal: f64, pitch: f64) -> BTreeMap<String, Quantity> {
    let mut fields = BTreeMap::new();
    fields.insert("nominal".to_string(), Quantity::mm(nominal));
    fields.insert("pitch".to_string(), Quantity::mm(pitch));
    fields
}

/// The canonical `M<size>x<length>` designation string for a cap screw (e.g.
/// `M8x20`), built from the already-canonical size designation and an integer
/// length.
fn canonical_screw_designation(size: &str, length: f64) -> String {
    format!("{}x{}", size, crate::ir::format_value(length))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::ir::{MountingRole, StandardPartKind};

    fn span() -> Span {
        Span::new(0, 0)
    }

    // -- cap screw ----------------------------------------------------------

    #[test]
    fn cap_screw_m8x20_is_purchased_with_the_expected_dimensions() {
        let screw = cap_screw("M8x20", span()).expect("M8x20 builds");
        assert_eq!(screw.kind, StandardPartKind::CapScrew);
        assert_eq!(screw.designation, "M8x20");
        // The headline distinction: it is purchased, not fabricated.
        assert!(screw.is_purchased());
        assert!(matches!(&screw.process, Process::Purchased { norm } if norm == "ISO 4762"));
        // Dimensions from the cited table.
        assert_eq!(screw.dimensions["nominal"].value, 8.0);
        assert_eq!(screw.dimensions["length"].value, 20.0);
        assert_eq!(screw.dimensions["head_diameter"].value, 13.0);
        assert_eq!(screw.dimensions["head_height"].value, 8.0);
        assert_eq!(screw.dimensions["key_size"].value, 6.0);
        assert_eq!(screw.dimensions["pitch"].value, 1.25);
    }

    #[test]
    fn cap_screw_requires_a_clearance_hole_and_provides_a_clamp() {
        let screw = cap_screw("M8x20", span()).expect("M8x20 builds");
        let reqs: Vec<&MountingInterface> = screw.requirements().collect();
        assert_eq!(reqs.len(), 1, "exactly the clearance hole");
        assert_eq!(reqs[0].role, MountingRole::Requires);
        assert_eq!(reqs[0].label, "clearance_hole");
        match &reqs[0].signature {
            Signature::Bore { d, .. } => assert_eq!(d.value, 8.0, "M8 clearance hole at d8"),
            other => panic!("clearance hole should be a Bore, got {other:?}"),
        }
        let provs: Vec<&MountingInterface> = screw.provisions().collect();
        assert_eq!(provs.len(), 1);
        assert_eq!(provs[0].label, "clamp");
    }

    #[test]
    fn cap_screw_envelope_is_a_two_segment_stack_not_a_thread() {
        let screw = cap_screw("M8x20", span()).expect("M8x20 builds");
        let Envelope::StackedCylinders { segments } = &screw.envelope else {
            panic!(
                "cap screw envelope should be stacked cylinders, got {:?}",
                screw.envelope
            );
        };
        assert_eq!(segments.len(), 2, "shank + head");
        assert_eq!(segments[0].0.value, 8.0); // shank diameter
        assert_eq!(segments[0].1.value, 20.0); // shank length
        assert_eq!(segments[1].0.value, 13.0); // head diameter
        assert_eq!(segments[1].1.value, 8.0); // head height
    }

    #[test]
    fn cap_screw_rejects_unknown_size_and_nonstandard_length_without_panic() {
        // M7 is not in the table.
        assert!(cap_screw("M7x20", span()).is_err());
        // M8x23 is a real size but not a listed standard length.
        assert!(cap_screw("M8x23", span()).is_err());
        // A bare size has no length.
        assert!(cap_screw("M8", span()).is_err());
        // Garbage.
        assert!(cap_screw("nonsense", span()).is_err());
    }

    #[test]
    fn small_cap_screws_and_nuts_canonicalize_their_designation() {
        // M2 and M2.5 (source spelling `M2_5`) are in the ISO 4762 / ISO 4032 tables.
        let m2 = cap_screw("M2x6", span()).expect("M2x6 builds");
        assert_eq!(m2.designation, "M2x6");
        assert_eq!(m2.dimensions["head_diameter"].value, 3.8);
        assert_eq!(m2.dimensions["key_size"].value, 1.5);
        assert_eq!(m2.dimensions["pitch"].value, 0.4);
        let m25 = cap_screw("M2_5x8", span()).expect("M2_5x8 builds");
        assert_eq!(m25.designation, "M2.5x8");
        assert_eq!(m25.dimensions["nominal"].value, 2.5);
        assert_eq!(m25.dimensions["head_height"].value, 2.5);
        // M2x25 is past the M2 stocked range (3..20).
        assert!(cap_screw("M2x25", span()).is_err());
        let nut = hex_nut("M2_5", span()).expect("M2.5 nut builds");
        assert_eq!(nut.designation, "M2.5");
        assert_eq!(nut.dimensions["width_across_flats"].value, 5.0);
        assert_eq!(nut.dimensions["thickness"].value, 2.0);
    }

    // -- hex nut ------------------------------------------------------------

    #[test]
    fn hex_nut_m8_is_purchased_with_the_expected_dimensions() {
        let nut = hex_nut("M8", span()).expect("M8 nut builds");
        assert_eq!(nut.kind, StandardPartKind::HexNut);
        assert_eq!(nut.designation, "M8");
        assert!(nut.is_purchased());
        assert_eq!(nut.dimensions["nominal"].value, 8.0);
        assert_eq!(nut.dimensions["width_across_flats"].value, 13.0);
        assert_eq!(nut.dimensions["thickness"].value, 6.8);
    }

    #[test]
    fn hex_nut_envelope_is_a_conservative_across_corners_cylinder() {
        // The envelope cylinder diameter is the across-CORNERS width (larger than
        // the across-flats 13mm) — a conservative bound on the hex prism.
        let nut = hex_nut("M8", span()).expect("M8 nut builds");
        let Envelope::Cylinder { diameter, height } = &nut.envelope else {
            panic!(
                "hex nut envelope should be a cylinder, got {:?}",
                nut.envelope
            );
        };
        assert!(diameter.value > 13.0, "across-corners exceeds across-flats");
        assert!((diameter.value - 13.0 * norms::ACROSS_CORNERS_FACTOR).abs() < 1e-9);
        assert_eq!(height.value, 6.8, "envelope height is the nut thickness");
    }

    #[test]
    fn hex_nut_thread_engagement_is_generic_not_a_press_fit_shaft() {
        // The nut's REQUIRES interface is a `ThreadEngagement` capability carrying
        // nominal + pitch — NOT a `Shaft { d, fit }`. A thread tolerance class is a
        // different tolerance system from an ISO 286 press-fit, so it must not be
        // carried in the press-fit-shaped `Shaft`+`FitSymbol` slot (a later fit
        // pass must never run ISO 286 arithmetic on a thread engagement).
        let nut = hex_nut("M8", span()).expect("M8 nut builds");
        let reqs: Vec<&MountingInterface> = nut.requirements().collect();
        assert_eq!(reqs.len(), 1, "exactly the threaded-shank requirement");
        assert_eq!(reqs[0].label, "threaded_shank");
        match &reqs[0].signature {
            Signature::Generic {
                struct_name,
                fields,
            } => {
                assert_eq!(struct_name, "ThreadEngagement");
                assert_eq!(fields["nominal"].value, 8.0, "M8 thread runs at d8");
                assert_eq!(fields["pitch"].value, 1.25, "M8 coarse pitch");
            }
            other => panic!("threaded shank should be a ThreadEngagement, got {other:?}"),
        }
        // It carries NO fit symbol (it is not a press-fit signature).
        assert!(
            reqs[0].signature.fit_symbol().is_none(),
            "a thread engagement must not carry an ISO 286 fit symbol"
        );
    }

    #[test]
    fn hex_nut_rejects_a_length_and_unknown_size() {
        // A nut has no length.
        assert!(hex_nut("M8x20", span()).is_err());
        // M7 is not in the table.
        assert!(hex_nut("M7", span()).is_err());
    }

    // -- ball bearing -------------------------------------------------------

    #[test]
    fn ball_bearing_608_is_purchased_with_boundary_dimensions() {
        let b = ball_bearing("608", span()).expect("608 builds");
        assert_eq!(b.kind, StandardPartKind::BallBearing);
        assert_eq!(b.designation, "608");
        assert!(b.is_purchased());
        assert!(matches!(&b.process, Process::Purchased { norm } if norm == "ISO 15 / DIN 625"));
        assert_eq!(b.dimensions["bore"].value, 8.0);
        assert_eq!(b.dimensions["outer_diameter"].value, 22.0);
        assert_eq!(b.dimensions["width"].value, 7.0);
    }

    #[test]
    fn ball_bearing_requires_shaft_seat_and_housing_bore() {
        let b = ball_bearing("608", span()).expect("608 builds");
        let reqs: Vec<&MountingInterface> = b.requirements().collect();
        assert_eq!(reqs.len(), 2, "shaft seat + housing bore");
        let seat = reqs
            .iter()
            .find(|m| m.label == "shaft_seat")
            .expect("a shaft seat");
        match &seat.signature {
            Signature::Shaft { d, .. } => assert_eq!(d.value, 8.0, "608 bore = 8mm seat"),
            other => panic!("shaft seat should be a Shaft, got {other:?}"),
        }
        let housing = reqs
            .iter()
            .find(|m| m.label == "housing_bore")
            .expect("a housing bore");
        match &housing.signature {
            Signature::Bore { d, .. } => assert_eq!(d.value, 22.0, "608 OD = 22mm housing bore"),
            other => panic!("housing bore should be a Bore, got {other:?}"),
        }
    }

    #[test]
    fn ball_bearing_envelope_is_an_annular_ring() {
        let b = ball_bearing("608", span()).expect("608 builds");
        let Envelope::AnnularRing {
            outer_diameter,
            bore,
            width,
        } = &b.envelope
        else {
            panic!(
                "bearing envelope should be an annular ring, got {:?}",
                b.envelope
            );
        };
        assert_eq!(outer_diameter.value, 22.0);
        assert_eq!(bore.value, 8.0);
        assert_eq!(width.value, 7.0);
    }

    #[test]
    fn ball_bearing_rejects_unknown_designation_without_panic() {
        assert!(ball_bearing("99999", span()).is_err());
        assert!(ball_bearing("not-a-bearing", span()).is_err());
    }
}
