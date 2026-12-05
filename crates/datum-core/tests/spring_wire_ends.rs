use datum_core::assembly::Transform;
use datum_core::material::WireMaterialId;
use datum_core::spring::wire_ends::{Extension, GuideFit, PinFit, SlotFit, Torsion};
use datum_core::spring::{GuideKind, Wire, SEAT_LINEAR_TOLERANCE};

const WIRE: Wire = Wire {
    d: 2.0,
    mean_d: 16.0,
    material: WireMaterialId::Dh,
};

fn close(actual: f64, expected: f64) {
    assert!(
        (actual - expected).abs() <= (1e-5 * expected.abs()).max(0.5e-6),
        "expected {expected}, got {actual}"
    );
}

#[test]
fn extension_matches_the_en_13906_2_fixture() {
    let spec = Extension::new(WIRE, 6.0, 10.0, 4.0).unwrap();
    close(spec.free_length(), 42.0);
    close(spec.rate(), 6.222204);
    close(spec.active_coils(), 6.0 + 81500.0 / 206000.0);
    let pose = spec.at(45.0).unwrap();
    close(pose.force(), 28.666612);
    let [body, bend, shear] = pose.strength;
    close(body.value, 171.169902);
    close(bend.value, 331.102284);
    close(shear.value, 182.497322);
    assert!(pose.strength.into_iter().all(|s| s.passes()));
    assert!(pose.preload.passes());
    assert!(pose.mean_d() < WIRE.mean_d);
    let entry = pose.hook_on().unwrap();
    assert_eq!(entry.length, [42.0, 45.0]);
    close(entry.stroke, 3.0);
    close(entry.peak_force, pose.force());
}

#[test]
fn extension_branch_and_strength_limits_are_distinct() {
    let spec = Extension::new(WIRE, 6.0, 10.0, 4.0).unwrap();
    let free = spec.free_length();
    let near = spec.at(free).unwrap();
    close(near.force(), 10.0);
    assert_eq!(near.preload.code, "E0834");
    assert!(!near.preload.passes());
    assert_eq!(spec.at(free - 1e-9).unwrap_err().code(), "E0834");
    assert!(!spec.at(free + 1e-9).unwrap().preload.passes());
    assert!(spec
        .at(free + SEAT_LINEAR_TOLERANCE)
        .unwrap()
        .preload
        .passes());
    assert_eq!(spec.at(free + 100.0).unwrap_err().code(), "E0850");
    assert_eq!(spec.range([45.0, 44.0]).unwrap_err().code(), "E0850");
    let overloaded = spec.at(60.0).unwrap();
    assert!(!overloaded.strength[1].passes());
    assert_eq!(overloaded.hook_on().unwrap_err().code(), "E0835");

    assert_eq!(
        Extension::new(WIRE, 6.0, 20.0, 4.0).unwrap_err().code(),
        "E0847"
    );
    assert_eq!(
        Extension::new(WIRE, 6.0, 10.0, 1.0).unwrap_err().code(),
        "E0830"
    );
    let limit = spec.initial_tension_screen();
    let below = 10.0 * (limit.bound / limit.value) * (1.0 - 1e-9);
    assert!(Extension::new(WIRE, 6.0, below, 4.0).is_ok());
    assert_eq!(
        Extension::new(WIRE, 6.0, below * (1.0 + 2e-9), 4.0)
            .unwrap_err()
            .code(),
        "E0847"
    );
}

#[test]
fn torsion_matches_the_en_13906_3_fixture() {
    let spec = Torsion::new(WIRE, 6.0, [5.0; 2]).unwrap();
    close(spec.angular_rate(), 534.797992);
    let angle = 30f64.to_radians();
    let pose = spec.at_pivot(angle / 2.0, angle / 2.0).unwrap();
    close(pose.torque(), 280.019574);
    close(pose.strength[0].value, 396.856993);
    close(pose.strength[1].value, 188.961579);
    close(pose.strength[2].value, 188.961579);
    close(pose.body_diameters()[0], 13.781491);
    close(pose.axial_span_max(), (pose.turns() + 1.5) * 2.025);
    assert!(pose.preload.passes());
    assert!(pose.strength.into_iter().all(|s| s.passes()));
    let mount = pose.leg_wind().unwrap();
    assert_eq!(mount.wind, [0.0, angle]);
    close(mount.peak_torque, pose.torque());
    assert_eq!(mount.wound_b, pose.legs()[1]);
}

#[test]
fn torsion_wind_is_signed_and_unwrapped() {
    let spec = Torsion::new(WIRE, 6.0, [5.0, 8.0]).unwrap();
    let [relaxed, almost] = spec.range([0.0, 1e-9]).unwrap();
    assert_eq!(relaxed.torque(), 0.0);
    assert_eq!(relaxed.preload.code, "E0834");
    assert!(!relaxed.preload.passes());
    assert!(!almost.preload.passes());
    close(almost.preload.bound, 0.025 / 5.0);
    assert!(spec.at(almost.preload.bound).unwrap().preload.passes());
    assert!(almost.torque() > 0.0);
    assert_eq!(spec.at_pivot(0.1, -0.2).unwrap_err().code(), "E0834");
    assert_eq!(spec.at(f64::INFINITY).unwrap_err().code(), "E0834");
    let wound = spec.at(2.0 * std::f64::consts::TAU).unwrap();
    assert!(wound.turns() > 7.0);
    assert!(wound.torque() > 2000.0);
    assert_eq!(wound.leg_wind().unwrap_err().code(), "E0835");
    assert_eq!(spec.at(1e6).unwrap_err().code(), "E0850");
    let long_leg = Torsion::new(WIRE, 6.0, [1000.0, 5.0]).unwrap();
    assert_eq!(long_leg.at(0.2).unwrap_err().code(), "E0850");
}

#[test]
fn extension_checks_both_pin_axes_capture_and_bearing() {
    let spec = Extension::new(WIRE, 6.0, 10.0, 4.0).unwrap();
    let a = Transform::IDENTITY;
    let b = Transform::translation(0.0, 0.0, 45.0);
    close(Extension::pin_gap(a, b).unwrap().length, 45.0);
    let bad_y = b.compose(&Transform::rotation(0.0, 0.0, 1.0, 0.2f64.to_radians()).unwrap());
    assert_eq!(Extension::pin_gap(a, bad_y).unwrap_err().code(), "E0832");

    let [hook, _] = spec.at(45.0).unwrap().hooks();
    assert_eq!(hook.pin_center(6.6), [0.0, 0.0, 6.6]);
    let fit = PinFit {
        diameter: [13.2, 13.3],
        span: [-2.0, 1.8],
        axial_retention: [true; 2],
        throat_max: 12.9,
        bearing_gap: 0.0,
    };
    assert!(hook.capture(fit).unwrap().into_iter().all(|m| m.passes()));
    for (bad, expected) in [
        (
            PinFit {
                throat_max: 13.2,
                ..fit
            },
            "E0847",
        ),
        (
            PinFit {
                axial_retention: [false, true],
                ..fit
            },
            "E0847",
        ),
        (
            PinFit {
                span: [-0.5, 1.8],
                ..fit
            },
            "E0847",
        ),
        (
            PinFit {
                bearing_gap: 0.05,
                ..fit
            },
            "E0838",
        ),
    ] {
        let failures: Vec<_> = hook
            .capture(bad)
            .unwrap()
            .into_iter()
            .filter(|m| !m.passes())
            .collect();
        assert_eq!(failures.len(), 1);
        assert_eq!(failures[0].code, expected);
    }
    assert_eq!(
        hook.capture(PinFit {
            throat_max: f64::NAN,
            ..fit
        })
        .unwrap_err()
        .code(),
        "W0831"
    );
}

#[test]
fn torsion_checks_mandrel_growth_and_leg_escape() {
    let spec = Torsion::new(WIRE, 6.0, [5.0; 2]).unwrap();
    let [lo, hi] = spec.range([0.0, 30f64.to_radians()]).unwrap();
    let fit = GuideFit {
        radius: [6.8, 6.82],
        drift: 0.01,
        covered_span: [-2.0, 15.0],
        running_clearance: 0.04,
        max_play: Some(0.3),
    };
    assert!(hi
        .mandrel(lo, fit, 16.0)
        .unwrap()
        .into_iter()
        .all(|m| m.passes()));
    let tight = GuideFit {
        radius: [6.86, 6.89],
        ..fit
    };
    assert!(lo
        .mandrel(lo, tight, 15.3)
        .unwrap()
        .into_iter()
        .all(|m| m.passes()));
    let fail: Vec<_> = hi
        .mandrel(lo, tight, 15.3)
        .unwrap()
        .into_iter()
        .filter(|m| !m.passes())
        .collect();
    assert!(fail.iter().any(|m| m.name == "minimum guide gap (mm)"));
    assert!(fail.iter().any(|m| m.name == "axial room (mm)"));
    assert!(fail.into_iter().all(|m| m.code == "E0837"));

    let bore = GuideFit {
        radius: [8.98, 9.0],
        ..fit
    };
    assert!(hi
        .guide(hi, GuideKind::Bore, bore)
        .unwrap()
        .into_iter()
        .all(|m| m.passes()));
    assert!(hi
        .guide(lo, GuideKind::Bore, bore)
        .unwrap()
        .into_iter()
        .any(|m| !m.passes() && m.code == "E0837"));

    let [leg, _] = hi.legs();
    let axle = Transform::translation(-2.0, 1.0, 5.0);
    let [x, y, _] = leg.tip;
    let target = [axle.trans[0], axle.trans[1] + x.hypot(y), 6.5];
    let placed_tip = hi.frame_for_leg_a(axle, target).unwrap().apply(leg.tip);
    for (actual, expected) in placed_tip.into_iter().zip(target) {
        close(actual, expected);
    }
    let slot = SlotFit {
        radial: [-1.25, 1.3],
        axial: [-1.3, 1.25],
        bearing_gap: 0.0,
    };
    assert!(leg.capture(slot).unwrap().into_iter().all(|m| m.passes()));
    let loose = SlotFit {
        radial: [-1.25, 0.98],
        bearing_gap: 0.04,
        ..slot
    };
    let failures: Vec<_> = leg
        .capture(loose)
        .unwrap()
        .into_iter()
        .filter(|l| !l.passes())
        .map(|l| l.code)
        .collect();
    assert_eq!(failures, ["E0847", "E0834"]);
}
