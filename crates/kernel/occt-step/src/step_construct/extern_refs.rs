// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `STEPConstruct_ExternRefs`: other files that a file refers to for the shape of a product.

use crate::entities::step_ap214::{
    AppliedDocumentReference, AppliedExternalIdentificationAssignment, DocumentReferenceItem, ExternalIdentificationItem,
};
use crate::entities::step_basic::*;
use crate::entities::step_repr::{
    CharacterizedDefinition, DescriptiveRepresentationItem, NextAssemblyUsageOccurrence, ProductDefinitionShape, PropertyDefinition,
    PropertyDefinitionRepresentation, Representation, RepresentationContext, RepresentationItem, RepresentedDefinition,
};
use crate::entities::step_shape::ShapeRepresentation;
use crate::entities::{text, Any, EntityClass, Handle, Ref, Text, ToAny};
use crate::interface::Graph;
use crate::step_control::WorkSession;
use crate::step_data::{MemberClass, MemberKind, SelectMember, StepModel};

/// One reference. The C++ keeps a list for each of these.
#[derive(Clone, Copy, Debug, Default)]
pub struct ExternRef {
    /// Of a file that is read: the `AppliedDocumentReference`. Of one that is written: an
    /// `AppliedExternalIdentificationAssignment`, or for AP203 a `ProductDefinitionWithAssociatedDocuments`.
    pub aeia: Handle<Any>,
    /// A `RoleAssociation`, or for AP203 the `Document`.
    pub role: Handle<Any>,
    pub format: Handle<PropertyDefinitionRepresentation>,
    pub shape: Handle<ProductDefinition>,
    pub doc_type: Handle<Any>,
    pub is_ap214: bool,
    /// For AP203: the number in the model of the product definition that is replaced.
    pub replace_num: i32,
    pub doc_file: Handle<DocumentFile>,
}

#[derive(Clone, Debug, Default)]
pub struct ExternRefs {
    pub refs: Vec<ExternRef>,
    shared_prpc: Handle<ProductRelatedProductCategory>,
    shared_doc_type: Handle<DocumentType>,
    shared_pdc: Handle<ProductDefinitionContext>,
    shared_pc: Handle<ProductContext>,
    /// `SetAP214APD`.
    pub apd: Handle<ApplicationProtocolDefinition>,
}

fn is_filled(text: &Text) -> Option<&str> {
    text.as_deref().filter(|t| !t.is_empty())
}

/// Whether a name is that of a STEP file, by its end.
pub fn names_step(name: &str) -> bool {
    let end = name.rsplit_once('.').map_or("", |n| n.1);
    ["stp", "step", "p21"].iter().any(|e| e.eq_ignore_ascii_case(end))
}

/// The name that a file has itself.
fn own_name(file: Option<&DocumentFile>) -> Option<&str> {
    is_filled(&file?.id).or_else(|| is_filled(&file?.name))
}

impl ExternRefs {
    /// `Clear`.
    pub fn clear(&mut self) {
        *self = Self::default();
    }

    /// `LoadExternRefs`: finds the references of a file. `false`: there are none.
    pub fn load(&mut self, ws: &WorkSession) -> bool {
        let (model, graph) = (&ws.model, &*ws.tp.graph);
        let of_class = |class| model.entities().filter(move |&r| model.class_of(r) == class);
        let mut pdwads: Vec<_> =
            of_class(ProductDefinitionWithAssociatedDocuments::CLASS).filter_map(|r| model.cast(r)).collect();
        for adr in of_class(AppliedDocumentReference::CLASS).filter_map(|r| model.cast::<AppliedDocumentReference>(r)) {
            let pdwad = find_pdwad_and_exclude_excess(model, adr, &mut pdwads, graph);
            let role = graph.sharings_of::<RoleAssociation>(model, adr).last();
            let used = graph.shareds(model, adr);
            let shape = used.iter().rev().find_map(|&r| model.cast::<ProductDefinition>(r));

            let mut doc_file = None;
            let mut format = None;
            let mut doc_type = None;
            let documents = pdwad.map_or(used, |p| graph.shareds(model, p));
            'documents: for file in documents.iter().filter_map(|&r| model.cast::<DocumentFile>(r)) {
                doc_file = Some(file);
                for &user in graph.sharings(file) {
                    if model.is_kind(user, PropertyDefinition::CLASS) {
                        let has_shape = |r: &Ref<PropertyDefinitionRepresentation>| {
                            model.is_kind(model[*r].used_representation, ShapeRepresentation::CLASS)
                        };
                        format = graph.sharings_of(model, user).filter(has_shape).last().or(format);
                    }
                    doc_type = model.cast::<DocumentRepresentationType>(user).or(doc_type);
                    if doc_type.is_some() && format.is_some() {
                        break 'documents;
                    }
                }
            }
            if doc_file.is_some() {
                self.refs.push(ExternRef {
                    aeia: adr.to_any(),
                    role: role.to_any(),
                    format,
                    shape,
                    doc_type: doc_type.to_any(),
                    is_ap214: true,
                    replace_num: 0,
                    doc_file,
                });
            }
        }
        self.refs.extend(pdwads.into_iter().map(|p| ExternRef { shape: Some(p.into()), ..ExternRef::default() }));
        !self.refs.is_empty()
    }

    /// `FileName`: the name of the file. `num` counts from 0 on, as in the other functions. Empty: there is none.
    ///
    /// The file may have two names, and the second one counts if there is no file with the first. `exists`: whether there is
    /// one with this name. If there is none with either, the name is the first one.
    pub fn file_name(&self, ws: &mut WorkSession, num: usize, exists: &mut dyn FnMut(&str) -> bool) -> String {
        let (model, graph) = (&ws.model, &*ws.tp.graph);
        let Some(reference) = self.refs.get(num) else { return String::new() };
        let doc_file = if reference.doc_file.is_some() {
            reference.doc_file
        } else if reference.is_ap214 {
            let Some(adr) = model.cast::<AppliedDocumentReference>(reference.aeia) else { return String::new() };
            let pdwad = find_pdwad_and_exclude_excess(model, adr, &mut Vec::new(), graph);
            let used = pdwad.map_or_else(|| graph.shareds(model, adr), |p| graph.shareds(model, p));
            used.iter().rev().find_map(|&r| model.cast::<DocumentFile>(r))
        } else {
            let pdwad = model.get::<ProductDefinitionWithAssociatedDocuments>(reference.shape);
            let documents = pdwad.map_or(&[][..], |p| &p.doc_ids);
            let name = documents.iter().flatten().find_map(|&d| is_filled(&model[d].name));
            return name.unwrap_or("").into();
        };
        let assignment =
            doc_file.and_then(|f| graph.sharings_of::<AppliedExternalIdentificationAssignment>(model, f).next());
        let mut name = None;
        if let Some(assignment) = assignment {
            // Some files have the number of an entity there.
            name = is_filled(&model[assignment].assigned_id).filter(|n| !n.starts_with('#'));
            if name.is_none() {
                let member = model[assignment].source.and_then(|s| model.member(model[s].source_id));
                let named = |m: &&SelectMember| m.member_class() == MemberClass::Named && m.kind() == MemberKind::String;
                name = member.filter(named).map(SelectMember::string).filter(|n| !n.is_empty());
            }
        }
        let file = doc_file.map(|f| &model[f]);
        let of_file = own_name(file);
        let there = [name, of_file].into_iter().flatten().find(|name| exists(name)).map(String::from);
        let Some(first) = name.or(of_file).map(String::from) else { return String::new() };
        if let Some(file) = doc_file {
            match &there {
                None => ws.tp.add_fail(file, format!("Can not read external file {first}")),
                Some(other) if *other != first => ws.tp.add_warning(
                    file,
                    format!(
                        "External file with name from entity AEIA ({first}) not existed => use file name from \
                         DocumentFile entity - {other}"
                    ),
                ),
                Some(_) => {}
            }
        }
        there.unwrap_or(first)
    }

    /// `ProdDef`.
    pub fn prod_def(&self, num: usize) -> Handle<ProductDefinition> {
        self.refs.get(num)?.shape
    }

    /// `DocFile`.
    pub fn doc_file(&self, num: usize) -> Handle<DocumentFile> {
        self.refs.get(num)?.doc_file
    }

    /// `Format`.
    pub fn format<'a>(&self, model: &'a StepModel, num: usize) -> Option<&'a str> {
        let reference = self.refs.get(num).filter(|r| r.is_ap214)?;
        let items = &model[model[reference.format?].used_representation?].items;
        items.iter().find_map(|&i| model.get::<DescriptiveRepresentationItem>(i))?.description.as_deref()
    }

    /// Whether the file is said to be a STEP file. `None`: it is said to be something else.
    pub fn is_step(&self, model: &StepModel, num: usize) -> Option<bool> {
        let Some(format) = self.format(model, num) else { return Some(false) };
        ["STEP AP203", "STEP AP214"].iter().any(|f| f.eq_ignore_ascii_case(format)).then_some(true)
    }

    /// `AddExternRef`: makes a reference. What comes back is how many there are.
    ///
    /// For a file of AP203 the C++ also changes who is responsible for the product. The entities of that are not among those
    /// this crate knows.
    pub fn add(&mut self, ws: &mut WorkSession, file_name: &str, pd: Ref<ProductDefinition>, format: &str) -> usize {
        let model = &mut ws.model;
        if format.contains("203") {
            let kind = model.make(DocumentType { product_data_type: text("cad_filename") });
            let document = model.make(Document {
                id: text(""),
                name: text(file_name),
                description: text("CAD Model associated to the part"),
                kind: Some(kind),
            });
            let base = ProductDefinition { id: text(""), ..model[pd].clone() };
            let pdwad = model.make(ProductDefinitionWithAssociatedDocuments { base, doc_ids: vec![Some(document)] });
            let shapes: Vec<_> = ws.tp.graph.sharings_of::<ProductDefinitionShape>(model, pd).collect();
            for shape in shapes {
                model[shape].definition = CharacterizedDefinition(pdwad.to_any());
            }
            let links: Vec<_> = ws.tp.graph.sharings_of::<NextAssemblyUsageOccurrence>(model, pd).collect();
            for link in links {
                model[link].related_product_definition = ProductDefinitionOrReference(pdwad.to_any());
            }
            self.refs.push(ExternRef {
                aeia: pdwad.to_any(),
                role: document.to_any(),
                doc_type: kind.to_any(),
                replace_num: model.number(pd),
                ..ExternRef::default()
            });
            return self.refs.len();
        }

        let kind = model.make(DocumentType { product_data_type: text("") });
        let base = Document { id: text(file_name), name: text(""), description: None, kind: Some(kind) };
        let file = model.make(DocumentFile { base, object_name: text(""), object_description: None });

        let role = model.make(IdentificationRole { name: text("external document id and location"), description: None });
        let mut source = SelectMember::new(MemberClass::Named);
        source.set_string(file_name);
        source.set_name("IDENTIFIER");
        let source = model.make(source);
        let source = model.make(ExternalSource { source_id: SourceItem(source.to_any()) });
        let base = IdentificationAssignment { assigned_id: text(file_name), role: Some(role) };
        let assignment = model.make(AppliedExternalIdentificationAssignment {
            base: ExternalIdentificationAssignment { base, source: Some(source) },
            items: vec![ExternalIdentificationItem(file.to_any())],
        });
        let doc_type = model.make(DocumentRepresentationType { name: text("digital"), represented_document: Some(file.into()) });

        let reference = self.add_ap214(model, pd, file, file_name);
        let role = model.make(ObjectRole { name: text("mandatory"), description: None });
        let role = model.make(RoleAssociation { role: Some(role), item_with_role: RoleSelect(reference.to_any()) });

        let format = (!format.is_empty()).then(|| {
            let context = RepresentationContext { context_identifier: text(""), context_type: text("document parameters") };
            let context = model.make(context);
            let base = RepresentationItem { name: text("data format") };
            let item = model.make(DescriptiveRepresentationItem { base, description: text(format) });
            let representation = model.make(Representation {
                name: text("document format"),
                items: vec![Some(item.into())],
                context_of_items: Some(context),
            });
            let property = model.make(PropertyDefinition {
                name: text("document property"),
                description: text(""),
                definition: CharacterizedDefinition(file.to_any()),
            });
            model.make(PropertyDefinitionRepresentation {
                definition: RepresentedDefinition(property.to_any()),
                used_representation: Some(representation),
            })
        });
        self.refs.push(ExternRef {
            aeia: assignment.to_any(),
            role: role.to_any(),
            format,
            shape: Some(pd),
            doc_type: doc_type.to_any(),
            ..ExternRef::default()
        });
        self.refs.len()
    }

    /// `GetAP214APD`: the protocol of the documents.
    pub fn ap214_apd(&mut self, model: &mut StepModel) -> Ref<ApplicationProtocolDefinition> {
        if let Some(apd) = self.apd {
            return apd;
        }
        let application = model.make(ApplicationContext { application: text("") });
        let apd = model.make(ApplicationProtocolDefinition {
            status: text("version 1.1"),
            application_interpreted_model_schema_name: text("pdm_schema"),
            application_protocol_year: 1999,
            application: Some(application),
        });
        self.apd = Some(apd);
        apd
    }

    /// `checkAP214Shared`: makes what all references share.
    pub fn check_ap214_shared(&mut self, model: &mut StepModel) {
        if self.shared_prpc.is_none() {
            let base = ProductCategory { name: text("document"), description: None };
            self.shared_prpc = Some(model.make(ProductRelatedProductCategory { base, products: Vec::new() }));
        }
        if self.shared_doc_type.is_none() {
            let kind = DocumentType { product_data_type: text("configuration controlled document version") };
            self.shared_doc_type = Some(model.make(kind));
        }
        let apd = self.ap214_apd(model);
        let context = |name| ApplicationContextElement { name: text(name), frame_of_reference: model[apd].application };
        if self.shared_pdc.is_none() {
            let base = context("digital document definition");
            self.shared_pdc = Some(model.make(ProductDefinitionContext { base, life_cycle_stage: text("") }));
        }
        let context = |name| ApplicationContextElement { name: text(name), frame_of_reference: model[apd].application };
        if self.shared_pc.is_none() {
            let base = context("");
            self.shared_pc = Some(model.make(ProductContext { base, discipline_type: text("") }));
        }
    }

    /// `WriteExternRefs`: puts all references into the model. `ap203`: the file is of that schema.
    pub fn write(&self, model: &mut StepModel, ap203: bool) -> usize {
        for r in &self.refs {
            if ap203 {
                if let Some(aeia) = r.aeia {
                    model.replace_entity(r.replace_num, aeia);
                }
            } else {
                model.add_with_refs(r.aeia);
            }
            model.add_with_refs(r.role);
            if !ap203 {
                model.add_with_refs(r.format);
                model.add_with_refs(r.shape);
            }
            model.add_with_refs(r.doc_type);
        }
        model.add_with_refs(self.apd);
        model.add_with_refs(self.shared_prpc);
        self.refs.len()
    }

    /// `addAP214ExterRef`: the document as a product of its own, and the reference to it.
    fn add_ap214(
        &mut self,
        model: &mut StepModel,
        pd: Ref<ProductDefinition>,
        file: Ref<DocumentFile>,
        file_name: &str,
    ) -> Ref<AppliedDocumentReference> {
        self.check_ap214_shared(model);
        let document = model.make(Document { id: text(""), name: text(""), description: None, kind: self.shared_doc_type });
        let reference = model.make(AppliedDocumentReference {
            base: DocumentReference { assigned_document: Some(document), source: text("") },
            items: vec![DocumentReferenceItem(pd.to_any())],
        });

        let nb = self.shared_prpc.map_or(0, |p| model[p].products.len());
        let product = model.make(Product {
            id: text((20001 + nb).to_string()),
            name: text(format!("{file_name}-Doc")),
            description: text(""),
            frame_of_reference: vec![self.shared_pc],
        });
        let formation =
            model.make(ProductDefinitionFormation { id: text("1"), description: text(""), of_product: Some(product) });
        let equivalence = model.make(DocumentProductEquivalence {
            base: DocumentProductAssociation {
                name: text("equivalence"),
                description: None,
                relating_document: Some(document),
                related_product: ProductOrFormationOrDefinition(formation.to_any()),
            },
        });
        model.add_with_refs(equivalence);
        if let Some(category) = self.shared_prpc {
            model[category].products.push(Some(product));
        }
        let base = ProductDefinition {
            id: text("1"),
            description: text(""),
            formation: Some(formation),
            frame_of_reference: self.shared_pdc,
        };
        let pdwad = model.make(ProductDefinitionWithAssociatedDocuments { base, doc_ids: vec![Some(file.into())] });
        model.add_with_refs(pdwad);
        reference
    }
}

/// `findPDWADandExcludeExcess`: the product that is the document of a reference. Takes it out of `pdwads`, if it is there.
fn find_pdwad_and_exclude_excess(
    model: &StepModel,
    adr: Ref<AppliedDocumentReference>,
    pdwads: &mut Vec<Ref<ProductDefinitionWithAssociatedDocuments>>,
    graph: &Graph,
) -> Handle<ProductDefinitionWithAssociatedDocuments> {
    let mut found = None;
    for document in graph.shareds(model, adr).into_iter().filter(|&r| model.is_kind(r, Document::CLASS)) {
        for equivalence in graph.sharings_of::<DocumentProductEquivalence>(model, document) {
            for formation in graph.shareds(model, equivalence) {
                if !model.is_kind(formation, ProductDefinitionFormation::CLASS) {
                    continue;
                }
                found = graph.sharings_of(model, formation).last().or(found);
                if let Some(at) = pdwads.iter().position(|&p| Some(p) == found) {
                    pdwads.remove(at);
                    return found;
                }
            }
        }
    }
    found
}
