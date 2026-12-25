// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `TopOpeBRepDS.{hxx,cxx}`: the functions of the package.

use occt_topo::{Orientation, ShapeEnum, State};

use super::{Config, Kind};
use crate::error::{Error, Result};

/// `SPrint(TopAbs_State)`.
pub fn sprint_state(s: State) -> &'static str {
    match s {
        State::In => "IN",
        State::Out => "OU",
        State::On => "ON",
        State::Unknown => "UN",
    }
}

/// `SPrint(TopOpeBRepDS_Kind)`.
pub fn sprint_kind(k: Kind) -> &'static str {
    match k {
        Kind::Point => "PO",
        Kind::Curve => "CU",
        Kind::Surface => "SU",
        Kind::Vertex => "VE",
        Kind::Edge => "ED",
        Kind::Wire => "WI",
        Kind::Face => "FA",
        Kind::Shell => "SH",
        Kind::Solid => "SO",
        Kind::CompSolid => "CS",
        Kind::Compound => "CO",
        Kind::Unknown => "",
    }
}

/// `SPrint(TopOpeBRepDS_Kind, int, S1 = "", S2 = "")`.
pub fn sprint_kind_index(k: Kind, i: i32, s1: &str, s2: &str) -> String {
    let si = if (0..=9).contains(&i) { " " } else { "" };
    format!("{s1}({},{si}{i}){s2}", sprint_kind(k))
}

/// `SPrint(TopAbs_ShapeEnum)`.
pub fn sprint_shape_enum(t: ShapeEnum) -> Result<&'static str> {
    Ok(sprint_kind(shape_to_kind(t)?))
}

/// `SPrint(TopAbs_ShapeEnum, int)`.
pub fn sprint_shape_enum_index(t: ShapeEnum, i: i32) -> Result<String> {
    Ok(sprint_kind_index(shape_to_kind(t)?, i, "", ""))
}

/// `SPrint(TopAbs_Orientation)`.
pub fn sprint_orientation(o: Orientation) -> &'static str {
    o.to_str()
}

/// `SPrint(TopOpeBRepDS_Config)`.
pub fn sprint_config(c: Config) -> &'static str {
    match c {
        Config::UnshGeometry => "UNSH",
        Config::SameOriented => "SAME",
        Config::DiffOriented => "DIFF",
    }
}

/// `IsTopology`.
pub fn is_topology(k: Kind) -> bool {
    matches!(
        k,
        Kind::Compound
            | Kind::CompSolid
            | Kind::Solid
            | Kind::Shell
            | Kind::Face
            | Kind::Wire
            | Kind::Edge
            | Kind::Vertex
    )
}

/// `IsGeometry`.
pub fn is_geometry(k: Kind) -> bool {
    matches!(k, Kind::Surface | Kind::Curve | Kind::Point)
}

/// `ShapeToKind`.
pub fn shape_to_kind(s: ShapeEnum) -> Result<Kind> {
    Ok(match s {
        ShapeEnum::Vertex => Kind::Vertex,
        ShapeEnum::Edge => Kind::Edge,
        ShapeEnum::Wire => Kind::Wire,
        ShapeEnum::Face => Kind::Face,
        ShapeEnum::Shell => Kind::Shell,
        ShapeEnum::Solid => Kind::Solid,
        ShapeEnum::CompSolid => Kind::CompSolid,
        ShapeEnum::Compound => Kind::Compound,
        ShapeEnum::Shape => return Err(Error::Program("TopOpeBRepDS::ShapeToKind")),
    })
}

/// `KindToShape`.
pub fn kind_to_shape(k: Kind) -> ShapeEnum {
    match k {
        Kind::Vertex => ShapeEnum::Vertex,
        Kind::Edge => ShapeEnum::Edge,
        Kind::Wire => ShapeEnum::Wire,
        Kind::Face => ShapeEnum::Face,
        Kind::Shell => ShapeEnum::Shell,
        Kind::Solid => ShapeEnum::Solid,
        Kind::CompSolid => ShapeEnum::CompSolid,
        Kind::Compound => ShapeEnum::Compound,
        Kind::Point | Kind::Curve | Kind::Surface | Kind::Unknown => ShapeEnum::Shape,
    }
}
