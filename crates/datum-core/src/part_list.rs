//! What every body of one assembled deliverable is called, and which of them are the same thing:
//! the part list of an exploded sheet. The names and the rule are those of the bill of materials
//! ([`crate::bom`]) and of the print plan ([`crate::part_plan`]); nothing is decided here.

use crate::assembly::{member_display_names, AssemblyGraph};
use crate::assembly_export::{panel_nut_name, panel_nut_sites, NutSite};
use crate::bom::{line_key, site_line_key, LineKey};
use crate::ir::{Design, NutRef, ShapeId};
use crate::part_plan::{base_name, hinge_prints, HingePrint, PrintKey, PrintKeys};

/// What a body is.
#[derive(Clone, Debug)]
pub struct Item {
    /// Its line in the bill of materials, or the name it is registered with.
    pub name: Option<String>,
    /// What the source calls it, without the number of the copy.
    pub member: Option<String>,
    /// The bodies of an assembly with the same number here are one piece: the halves and the
    /// web of a living hinge.
    pub piece: Option<usize>,
    same: Same,
}

/// What makes two bodies the same thing.
#[derive(Clone, Debug, PartialEq)]
enum Same {
    /// One part name is one part.
    Named(String),
    Print(Box<PrintKey>),
    /// Without a digest a part is only itself.
    Shape(ShapeId),
    /// The first print like it, in [`PartItems::hinges`].
    Hinge(usize),
    Bought(LineKey),
    /// See [`Item::alone`].
    Alone(u32),
}

impl Item {
    /// Whether both are one line of the list.
    pub fn is_like(&self, other: &Item) -> bool {
        self.same == other.same
    }

    /// A body of which nothing is known but its name; `number` tells it from the others.
    pub fn alone(name: String, number: u32) -> Item {
        Item {
            name: None,
            member: Some(name),
            piece: None,
            same: Same::Alone(number),
        }
    }

    fn bought(key: LineKey) -> Item {
        Item {
            name: Some(key.label()),
            member: None,
            piece: None,
            same: Same::Bought(key),
        }
    }
}

/// The items of one assembly.
pub struct PartItems<'d> {
    design: &'d Design,
    graph: &'d AssemblyGraph,
    names: Vec<String>,
    keys: PrintKeys<'d>,
    hinges: Vec<HingePrint>,
    nuts: Vec<NutSite>,
}

impl<'d> PartItems<'d> {
    pub fn new(design: &'d Design, graph: &'d AssemblyGraph) -> Self {
        PartItems {
            design,
            graph,
            names: member_display_names(design, graph),
            keys: PrintKeys::new(design),
            hinges: hinge_prints(design, graph),
            nuts: panel_nut_sites(design, graph),
        }
    }

    /// Member `member` of the graph.
    pub fn member(&self, member: usize) -> Option<Item> {
        let hinge = |h: &HingePrint| [h.members.a, h.members.b].contains(&member);
        if let Some(at) = self.hinges.iter().position(hinge) {
            return self.hinge(at);
        }
        let name = base_name(self.names.get(member)?);
        Some(self.made(self.graph.parts.get(member)?.shape, name))
    }

    /// The bolt of connector `connector`, or the washer under its head.
    pub fn fastener(&self, connector: usize, washer: bool) -> Option<Item> {
        let connector = self.design.connectors.get(connector)?;
        let part = match washer {
            true => connector.washer(),
            false => connector.fastener(),
        };
        self.standard(part?)
    }

    /// The nut of the `panel_mount` with this number among the connectors.
    pub fn nut(&self, connector: usize) -> Option<Item> {
        let site = self.nuts.iter().find(|n| n.connector == connector)?;
        match site.nut.nut {
            NutRef::Standard(part) => self.standard(part),
            NutRef::Solid(shape) => {
                let name = base_name(&panel_nut_name(self.design, self.graph, site));
                Some(self.made(shape, name))
            }
        }
    }

    /// The spring of site `site`, or the web of its living hinge.
    pub fn spring(&self, site: usize) -> Option<Item> {
        if let Some(at) = self.hinges.iter().position(|h| h.site.0 == site) {
            return self.hinge(at);
        }
        let key = site_line_key(self.design, self.design.spring_sites.get(site)?)?;
        Some(Item::bought(key))
    }

    fn standard(&self, part: usize) -> Option<Item> {
        let part = self.design.standard_parts.get(part)?;
        Some(Item::bought(line_key(part)))
    }

    fn made(&self, shape: ShapeId, name: String) -> Item {
        let own = self.design.part_name(shape).map(str::to_string);
        let same = match (&own, self.keys.key(shape)) {
            (Some(own), _) => Same::Named(own.clone()),
            (None, Some(key)) => Same::Print(Box::new(key)),
            (None, None) => Same::Shape(shape),
        };
        Item {
            name: own,
            member: Some(name),
            piece: None,
            same,
        }
    }

    fn hinge(&self, at: usize) -> Option<Item> {
        let this = self.hinges.get(at)?;
        let first = (self.hinges.iter()).position(|h| self.keys.same_hinge(this, h))?;
        Some(Item {
            name: None,
            member: Some(self.hinges[first].name(&self.names)),
            piece: Some(at),
            same: Same::Hinge(first),
        })
    }
}
