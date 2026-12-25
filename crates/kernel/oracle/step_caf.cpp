// Trees of products, written by STEPCAFControl_Writer and read again by STEPCAFControl_Reader.
//
//   step_caf FIRST LAST [odd]      documents made by chance from the seeds FIRST..LAST; odd: some components are scaled or
//                                  mirrored
//   step_caf FIRST LAST some       only some labels are written, and only the last root of the file is read
//   step_caf FIRST LAST modes      without colours, names, layers or styles of components, by the bits of the seed
//   step_caf read FILE ...         only reads these files
//
// A document is a list of steps that the Rust test repeats: {"shapes":BREP,"steps":[...],"params":{...}}. "text" is what was
// written, "files" the files beside it, "tree" what the reader makes of the text.
#include <algorithm>
#include <cstring>
#include <fstream>
#include <iostream>
#include <map>
#include <sstream>
#include <string>
#include <vector>

#include <sys/wait.h>
#include <unistd.h>

#include <APIHeaderSection_MakeHeader.hxx>
#include <BRepAlgoAPI_Cut.hxx>
#include <BRepPrimAPI_MakeBox.hxx>
#include <BRepPrimAPI_MakeCone.hxx>
#include <BRepPrimAPI_MakeCylinder.hxx>
#include <BRepPrimAPI_MakeSphere.hxx>
#include <BRepPrimAPI_MakeTorus.hxx>
#include <BRepTools.hxx>
#include <BRep_Builder.hxx>
#include <DESTEP_Parameters.hxx>
#include <Interface_Static.hxx>
#include <Message.hxx>
#include <Message_Messenger.hxx>
#include <Message_Printer.hxx>
#include <Quantity_ColorRGBA.hxx>
#include <STEPCAFControl_ExternFile.hxx>
#include <STEPCAFControl_Reader.hxx>
#include <STEPCAFControl_Writer.hxx>
#include <StepData_StepModel.hxx>
#include <StepRepr_NextAssemblyUsageOccurrence.hxx>
#include <TCollection_HAsciiString.hxx>
#include <TDF_ChildIterator.hxx>
#include <TDataStd_Name.hxx>
#include <TDataStd_UAttribute.hxx>
#include <TDocStd_Document.hxx>
#include <TopExp.hxx>
#include <TopLoc_Location.hxx>
#include <TopoDS_Compound.hxx>
#include <TopoDS_Iterator.hxx>
#include <XCAFApp_Application.hxx>
#include <XCAFDoc.hxx>
#include <XCAFDoc_ColorTool.hxx>
#include <XCAFDoc_DocumentTool.hxx>
#include <XCAFDoc_GraphNode.hxx>
#include <XCAFDoc_LayerTool.hxx>
#include <XCAFDoc_ShapeTool.hxx>
#include <XSControl_WorkSession.hxx>
#include <gp_Ax1.hxx>
#include <gp_Trsf.hxx>

#include "oracle.hxx"
#include "step_common.hxx"

using Labels = NCollection_Sequence<TDF_Label>;
using step::json;

static std::string join(const std::vector<std::string>& parts) {
  std::string out;
  for (const auto& p : parts) out += (out.empty() ? "" : ",") + p;
  return out;
}

static std::string place(const TopLoc_Location& loc) {
  if (loc.IsIdentity()) return "null";
  const gp_Trsf t = loc.Transformation();
  std::vector<double> v;
  for (int i = 1; i <= 3; ++i)
    for (int j = 1; j <= 4; ++j) v.push_back(t.Value(i, j));
  return oracle::arr(v);
}

// ---- the tree as text ----

struct Tree {
  occ::handle<XCAFDoc_ShapeTool> shapes;
  occ::handle<XCAFDoc_LayerTool> layers;
  Labels top;

  // T3: the third label at the top. C3.2: the second component of it. S3.2: its second part.
  std::string label(const TDF_Label& l) const {
    for (int i = 1; i <= top.Length(); ++i) {
      if (top(i) == l) return "T" + std::to_string(i);
      if (!(l.Father() == top(i))) continue;
      const bool component = XCAFDoc_ShapeTool::IsAssembly(top(i));
      Labels all;
      if (component) XCAFDoc_ShapeTool::GetComponents(top(i), all);
      else XCAFDoc_ShapeTool::GetSubShapes(top(i), all);
      for (int k = 1; k <= all.Length(); ++k)
        if (all(k) == l) return (component ? "C" : "S") + std::to_string(i) + "." + std::to_string(k);
    }
    return "?";
  }

  static std::string look(const TDF_Label& l) {
    std::vector<std::string> out;
    TCollection_ExtendedString text;
    occ::handle<TDataStd_Name> name;
    if (l.FindAttribute(TDataStd_Name::GetID(), name)) text = name->Get();
    out.push_back("\"name\":" + json(TCollection_AsciiString(text).ToCString()));
    const char* kinds[] = {"generic", "surface", "curve"};
    for (int k = 0; k < 3; ++k) {
      Quantity_ColorRGBA c;
      if (XCAFDoc_ColorTool::GetColor(l, static_cast<XCAFDoc_ColorType>(k), c))
        out.push_back(std::string("\"") + kinds[k] + "\":" +
                      oracle::arr({c.GetRGB().Red(), c.GetRGB().Green(), c.GetRGB().Blue(), c.Alpha()}));
    }
    if (!XCAFDoc_ColorTool::IsVisible(l)) out.push_back("\"hidden\":true");
    return join(out);
  }

  static std::string shape(const TopoDS_Shape& s) {
    if (s.IsNull()) return "null";
    std::string out = "[" + std::to_string(s.ShapeType());
    for (const TopAbs_ShapeEnum t : {TopAbs_SOLID, TopAbs_FACE, TopAbs_EDGE, TopAbs_VERTEX}) {
      NCollection_IndexedMap<TopoDS_Shape, TopTools_ShapeMapHasher> all;
      TopExp::MapShapes(s, t, all);
      out += "," + std::to_string(all.Extent());
    }
    return out + "]";
  }

  std::string link(const TDF_Label& l) const {
    TDF_Label of;
    XCAFDoc_ShapeTool::GetReferredShape(l, of);
    return look(l) + ",\"of\":\"" + label(of) + "\",\"at\":" + place(XCAFDoc_ShapeTool::GetLocation(l));
  }

  void shuos(std::vector<std::string>& out) const {
    for (int i = 1; i <= top.Length(); ++i) {
      Labels components;
      XCAFDoc_ShapeTool::GetComponents(top(i), components);
      for (int k = 1; k <= components.Length(); ++k) {
        NCollection_Sequence<occ::handle<TDF_Attribute>> all;
        XCAFDoc_ShapeTool::GetAllComponentSHUO(components(k), all);
        for (const auto& a : all) {
          Labels above;
          TDF_Label at = a->Label();
          XCAFDoc_ShapeTool::GetSHUOUpperUsage(at, above);
          if (above.Length() > 0) continue;
          std::string path = "\"" + label(at.Father()) + "\"";
          for (;;) {
            Labels below;
            XCAFDoc_ShapeTool::GetSHUONextUsage(at, below);
            if (below.Length() == 0) break;
            at = below(1);
            path += ",\"" + label(at.Father()) + "\"";
          }
          std::string l = look(a->Label());
          l = l.substr(l.find(",") == std::string::npos ? l.size() : l.find(","));
          out.push_back("{\"path\":[" + path + "]" + l + "}");
        }
      }
    }
  }

  std::string text() const {
    std::vector<std::string> out;
    for (int i = 1; i <= top.Length(); ++i) {
      const TDF_Label l = top(i);
      if (XCAFDoc_ShapeTool::IsReference(l)) {
        out.push_back("{" + link(l) + "}");
        continue;
      }
      std::string s = "{" + look(l) + ",\"shape\":" + shape(XCAFDoc_ShapeTool::GetShape(l));
      Labels all;
      std::vector<std::string> below;
      if (XCAFDoc_ShapeTool::IsAssembly(l)) {
        XCAFDoc_ShapeTool::GetComponents(l, all);
        for (const auto& c : all) below.push_back("{" + link(c) + "}");
        s += ",\"components\":[" + join(below) + "]";
      } else if (XCAFDoc_ShapeTool::GetSubShapes(l, all)) {
        for (const auto& c : all)
          below.push_back("{" + look(c) + ",\"shape\":" + shape(XCAFDoc_ShapeTool::GetShape(c)) +
                          ",\"at\":" + place(XCAFDoc_ShapeTool::GetShape(c).Location()) + "}");
        s += ",\"parts\":[" + join(below) + "]";
      }
      for (TDF_ChildIterator it(l); it.More(); it.Next()) {
        if (!XCAFDoc_ShapeTool::IsExternRef(it.Value())) continue;
        NCollection_Sequence<occ::handle<TCollection_HAsciiString>> files;
        XCAFDoc_ShapeTool::GetExternRefs(it.Value(), files);
        for (const auto& f : files) s += ",\"file\":" + json(f->ToCString());
      }
      out.push_back(s + "}");
    }
    std::string all = "{\"top\":[" + join(out) + "]";
    out.clear();
    Labels free;
    shapes->GetFreeShapes(free);
    for (const auto& l : free) out.push_back("\"" + label(l) + "\"");
    all += ",\"free\":[" + join(out) + "]";
    out.clear();
    Labels of;
    layers->GetLayerLabels(of);
    for (const auto& l : of) {
      TCollection_ExtendedString name;
      layers->GetLayer(l, name);
      Labels members;
      XCAFDoc_LayerTool::GetShapesOfLayer(l, members);
      std::vector<std::string> m;
      for (const auto& x : members) m.push_back("\"" + label(x) + "\"");
      out.push_back("{\"name\":" + json(TCollection_AsciiString(name).ToCString()) +
                    ",\"visible\":" + (layers->IsVisible(l) ? "true" : "false") + ",\"members\":[" + join(m) + "]}");
    }
    all += ",\"layers\":[" + join(out) + "]";
    out.clear();
    shuos(out);
    return all + ",\"styles\":[" + join(out) + "]}";
  }
};

static occ::handle<TDocStd_Document> new_document() {
  occ::handle<TDocStd_Document> doc;
  XCAFApp_Application::GetApplication()->NewDocument("BinXCAF", doc);
  return doc;
}

static std::string tree(const occ::handle<TDocStd_Document>& doc) {
  Tree t{XCAFDoc_DocumentTool::ShapeTool(doc->Main()), XCAFDoc_DocumentTool::LayerTool(doc->Main()), {}};
  t.shapes->GetShapes(t.top);
  return t.text();
}

static bool some = false;
static int without = 0;

static std::string read(const std::string& name, const std::string& text, double unit) {
  std::istringstream in(text);
  STEPCAFControl_Reader reader;
  reader.SetGDTMode(false);
  reader.SetMatMode(false);
  reader.SetPropsMode(false);
  reader.SetViewMode(false);
  reader.SetMetaMode(false);
  reader.SetSHUOMode((without & 8) == 0);
  reader.SetColorMode((without & 1) == 0);
  reader.SetNameMode((without & 2) == 0);
  reader.SetLayerMode((without & 4) == 0);
  const auto doc = new_document();
  std::string out = "null";
  try {
    if (reader.ReadStream(name.c_str(), in) == IFSelect_RetDone) {
      if (unit > 0) XCAFDoc_DocumentTool::SetLengthUnit(doc, unit, UnitsMethods_LengthUnit_Millimeter);
      if (some) reader.TransferOneRoot(reader.NbRootsForTransfer(), doc);
      else reader.Transfer(doc);
      out = tree(doc);
    }
  } catch (const Standard_Failure& e) {
    out = json(e.what());
  }
  XCAFApp_Application::GetApplication()->Close(doc);
  return out;
}

// ---- documents made by chance ----

struct Chance {
  oracle::Rng rng;
  int below(int n) { return static_cast<int>(rng.next() % static_cast<uint64_t>(n)); }
  bool one_in(int n) { return below(n) == 0; }
  double size() { return 1. + below(40) * 0.25; }
};

static TopoDS_Shape part(Chance& c, int kind) {
  BRep_Builder b;
  switch (kind) {
    case 0: return BRepPrimAPI_MakeBox(c.size(), c.size(), c.size()).Shape();
    case 1: return BRepPrimAPI_MakeCylinder(c.size(), c.size()).Shape();
    case 2: return BRepPrimAPI_MakeCone(c.size(), 0.5, c.size()).Shape();
    case 3: return BRepPrimAPI_MakeSphere(c.size()).Shape();
    case 4: return BRepPrimAPI_MakeTorus(20., c.size()).Shape();
    case 5: return BRepAlgoAPI_Cut(BRepPrimAPI_MakeBox(12., 12., 12.).Shape(),
                                   BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(6, 6, -1), gp::DZ()), 3., 20.).Shape()).Shape();
    case 6: {
      TopoDS_Compound all;
      b.MakeCompound(all);
      b.Add(all, BRepPrimAPI_MakeBox(c.size(), 2., 3.).Shape());
      b.Add(all, BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(50, 0, 0), gp::DX()), 2., c.size()).Shape());
      return all;
    }
    case 7: {
      NCollection_IndexedMap<TopoDS_Shape, TopTools_ShapeMapHasher> shells;
      TopExp::MapShapes(BRepPrimAPI_MakeBox(c.size(), c.size(), 2.).Shape(), TopAbs_SHELL, shells);
      return shells(1);
    }
    case 8: {
      NCollection_IndexedMap<TopoDS_Shape, TopTools_ShapeMapHasher> faces;
      TopExp::MapShapes(BRepPrimAPI_MakeCylinder(c.size(), 5.).Shape(), TopAbs_FACE, faces);
      return faces(1);
    }
    default: {
      // The same body twice, once turned.
      const TopoDS_Shape box = BRepPrimAPI_MakeBox(c.size(), 3., 4.).Shape();
      gp_Trsf t;
      t.SetRotation(gp_Ax1(gp_Pnt(0, 0, 0), gp_Dir(1, 1, 1)), 0.5);
      TopoDS_Compound all;
      b.MakeCompound(all);
      b.Add(all, box);
      b.Add(all, box.Located(TopLoc_Location(t)));
      return all;
    }
  }
}

// The numbers of a transformation as it is stored: a scale, a matrix, a move. "odd": every eighth is scaled or mirrored.
static bool odd = false;
static std::string raw(const TopLoc_Location& loc) {
  if (loc.IsIdentity()) return "null";
  const gp_Trsf t = loc.Transformation();
  std::vector<double> v{t.ScaleFactor(), static_cast<double>(t.Form())};
  for (int i = 1; i <= 3; ++i)
    for (int j = 1; j <= 3; ++j) v.push_back(t.HVectorialPart().Value(i, j));
  for (int i = 1; i <= 3; ++i) v.push_back(t.TranslationPart().Coord(i));
  return oracle::arr(v);
}

static TopLoc_Location some_place(Chance& c) {
  if (c.one_in(3)) return TopLoc_Location();
  gp_Trsf t, move;
  if (odd && c.one_in(6)) {
    if (c.one_in(2)) t.SetScale(gp_Pnt(1, 2, 0), 0.5 * (1 + c.below(5)));
    else t.SetMirror(gp_Ax2(gp_Pnt(1, 2, 0), gp_Dir(c.below(3), 1, 0)));
    move.SetTranslation(gp_Vec(10. * c.below(9), 0, 1));
    return TopLoc_Location(move * t);
  }
  if (!c.one_in(3)) t.SetRotation(gp_Ax1(gp_Pnt(1, 2, 3), gp_Dir(1, c.below(3), 2)), 0.25 * (1 + c.below(9)));
  move.SetTranslation(gp_Vec(10. * c.below(9), -3. * c.below(9), c.below(9)));
  return TopLoc_Location(move * t);
}

static const char* NAMES[] = {"part",  "Gelenkschraube M6", " blanks around ", "Kopf \xc3\xa4\xc3\xb6\xc3\xbc", "it's", "a\\b", "",
                              "part",  "\xe6\x97\xa5\xe6\x9c\xac", "x/y;z", "\xf0\x9f\x94\xa9 bolt", "3-BS-A-2030_Kopf_B"};

// The document only, where OCCT cannot write it.
static bool only_steps = false;

static std::string make(uint64_t seed) {
  Chance c{oracle::Rng(seed * 7919 + 13)};
  std::vector<std::string> steps;
  // All shapes as they are once they were text.
  const int nb_shapes = 1 + c.below(5);
  std::string brep;
  std::vector<TopoDS_Shape> pool;
  {
    BRep_Builder b;
    TopoDS_Compound all, back;
    b.MakeCompound(all);
    for (int i = 0; i < nb_shapes; ++i) b.Add(all, part(c, c.below(10)));
    BRepTools::Clean(all);
    std::ostringstream out;
    BRepTools::Write(all, out);
    brep = out.str();
    std::istringstream in(brep);
    TopoDS_Shape read;
    BRepTools::Read(read, in, b);
    for (TopoDS_Iterator it(read); it.More(); it.Next()) pool.push_back(it.Value());
  }

  const auto doc = new_document();
  const auto shapes = XCAFDoc_DocumentTool::ShapeTool(doc->Main());
  const auto colors = XCAFDoc_DocumentTool::ColorTool(doc->Main());
  const auto layers = XCAFDoc_DocumentTool::LayerTool(doc->Main());
  std::vector<TDF_Label> labels;
  const auto step = [&](const std::string& s) { steps.push_back("[" + s + "]"); };
  const auto name = [&](const TDF_Label& l, int k, bool always) {
    if (!always && c.one_in(6)) return;
    std::string n = NAMES[c.below(12)];
    if (c.one_in(2)) n += " " + std::to_string(k);
    TDataStd_Name::Set(l, TCollection_ExtendedString(n.c_str(), true));
    step("\"name\"," + std::to_string(k) + "," + json(n));
  };
  const auto add = [&](const TDF_Label& l) {
    labels.push_back(l);
    return static_cast<int>(labels.size()) - 1;
  };

  if (c.one_in(5)) {
    const double unit = c.one_in(2) ? 25.4 : 1000.;
    XCAFDoc_DocumentTool::SetLengthUnit(doc, unit, UnitsMethods_LengthUnit_Millimeter);
    step("\"unit\"," + oracle::num(unit));
  }
  std::vector<int> products, components, parts;
  std::map<int, int> product_of;
  for (int i = 0; i < nb_shapes; ++i) {
    const TopLoc_Location at = c.one_in(6) ? some_place(c) : TopLoc_Location();
    const TDF_Label l = shapes->AddShape(pool[i].Located(at), false);
    const int k = add(l);
    step("\"shape\"," + std::to_string(i) + "," + raw(at));
    name(l, k, false);
    if (at.IsIdentity()) products.push_back(k);
    const TopAbs_ShapeEnum types[] = {TopAbs_FACE, TopAbs_EDGE, TopAbs_SOLID, TopAbs_FACE, TopAbs_SHELL};
    while (at.IsIdentity() && c.one_in(2)) {
      const TopAbs_ShapeEnum type = types[c.below(5)];
      NCollection_IndexedMap<TopoDS_Shape, TopTools_ShapeMapHasher> all;
      TopExp::MapShapes(pool[i], type, all);
      if (all.Extent() == 0) continue;
      const int which = 1 + c.below(all.Extent());
      const TDF_Label sub = shapes->AddSubShape(l, all(which));
      if (sub.IsNull()) continue;
      const int s = add(sub);
      step("\"part\"," + std::to_string(k) + "," + std::to_string(type) + "," + std::to_string(which));
      parts.push_back(s);
      if (c.one_in(3)) name(sub, s, true);
    }
  }
  const int nb_assemblies = products.empty() ? 0 : c.below(4);
  for (int i = 0; i < nb_assemblies; ++i) {
    const TDF_Label l = shapes->NewShape();
    const int k = add(l);
    step("\"assembly\"");
    name(l, k, false);
    for (int n = 1 + c.below(4); n > 0; --n) {
      const int of = products[products.size() - 1 - c.below(std::min<int>(4, products.size()))];
      const TopLoc_Location at = some_place(c);
      const TDF_Label component = shapes->AddComponent(l, labels[of], at);
      const int m = add(component);
      step("\"component\"," + std::to_string(k) + "," + std::to_string(of) + "," + raw(at));
      name(component, m, false);
      components.push_back(m);
      product_of[m] = of;
    }
    products.push_back(k);
  }
  shapes->UpdateAssemblies();
  step("\"update\"");

  const auto color = [&](const TDF_Label& l, const std::string& of) {
    const XCAFDoc_ColorType type = static_cast<XCAFDoc_ColorType>(c.below(3));
    float rgb[3];
    for (float& x : rgb) x = c.one_in(2) ? static_cast<float>(c.below(2)) : static_cast<float>(c.below(255) / 255.);
    if (c.one_in(8)) rgb[0] = std::min(1.f, rgb[0] + 5e-5f);
    const float alpha = c.one_in(4) ? 0.25f * c.below(4) : 1.f;
    colors->SetColor(l, Quantity_ColorRGBA(rgb[0], rgb[1], rgb[2], alpha), type);
    step("\"color\"," + of + "," + std::to_string(type) + "," + oracle::arr({rgb[0], rgb[1], rgb[2], alpha}));
  };
  const auto hide = [&](const TDF_Label& l, const std::string& of) {
    colors->SetVisibility(l, false);
    step("\"hide\"," + of);
  };
  const bool plain = c.one_in(3);
  for (size_t k = 0; !plain && k < labels.size(); ++k) {
    for (int n = c.below(4); n > 1; --n) color(labels[k], std::to_string(k));
    if (c.one_in(8)) hide(labels[k], std::to_string(k));
  }
  for (int n = plain || !c.one_in(3) ? 0 : 1 + c.below(3); n > 0; --n) {
    const std::string layer = NAMES[c.below(12)];
    const bool visible = !c.one_in(3);
    const TDF_Label l = layers->AddLayer(TCollection_ExtendedString(layer.c_str(), true), visible);
    layers->SetVisibility(l, visible);
    std::string members;
    for (int m = c.below(4); m > 0; --m) {
      const int k = c.below(static_cast<int>(labels.size()));
      layers->SetLayer(labels[k], l);
      members += (members.empty() ? "" : ",") + std::to_string(k);
    }
    step("\"layer\"," + json(layer) + "," + (visible ? "true" : "false") + ",[" + members + "]");
  }
  // Styles for one place in the tree.
  for (int n = plain || components.empty() || !c.one_in(3) ? 0 : 1 + c.below(3); n > 0; --n) {
    std::vector<int> way{components[c.below(static_cast<int>(components.size()))]};
    for (;;) {
      std::vector<int> below;
      for (const int m : components)
        if (labels[m].Father() == labels[product_of[way.back()]]) below.push_back(m);
      if (below.empty() || (way.size() > 1 && c.one_in(4))) break;
      way.push_back(below[c.below(static_cast<int>(below.size()))]);
    }
    if (way.size() < 2) continue;
    Labels path;
    std::string text;
    for (const int m : way) {
      path.Append(labels[m]);
      text += (text.empty() ? "" : ",") + std::to_string(m);
    }
    occ::handle<XCAFDoc_GraphNode> shuo;
    shapes->SetSHUO(path, shuo);
    step("\"style\",[" + text + "]");
    if (!c.one_in(4)) color(shuo->Label(), "\"style\"");
    if (c.one_in(4)) hide(shuo->Label(), "\"style\"");
  }

  STEPCAFControl_Writer writer;  // The parameters are there once there was one.
  DESTEP_Parameters params;
  params.InitFromStatic();
  const int schemas[] = {4, 4, 4, 1, 2, 5};
  const int units[] = {2, 2, 2, 2, 1, 6};
  params.WriteSchema = static_cast<DESTEP_Parameters::WriteMode_StepSchema>(schemas[c.below(6)]);
  params.WriteUnit = static_cast<UnitsMethods_LengthUnit>(units[c.below(6)]);
  params.WriteSubshapeNames = c.one_in(2);
  params.WriteSurfaceCurMode = c.one_in(5) ? false : true;
  const bool multi = c.one_in(8);

  writer.SetDimTolMode(false);
  writer.SetMaterialMode(false);
  writer.SetPropsMode(false);
  writer.SetMetadataMode(false);
  writer.SetColorMode((without & 1) == 0);
  writer.SetNameMode((without & 2) == 0);
  writer.SetLayerMode((without & 4) == 0);
  writer.SetSHUOMode((without & 8) == 0);
  std::string text = "null", files, error = "null", only;
  Labels chosen;
  for (int n = some ? 1 + c.below(2) : 0; n > 0; --n) {
    int k;
    do k = c.below(static_cast<int>(labels.size()));
    while (std::find(parts.begin(), parts.end(), k) != parts.end());
    chosen.Append(labels[k]);
    only += (only.empty() ? "" : ",") + std::to_string(k);
  }
  try {
    if (only_steps) throw Standard_Failure("crashed");
    if (some) writer.Transfer(chosen, params, STEPControl_AsIs, multi ? "of_" : nullptr);
    else writer.Transfer(doc, params, STEPControl_AsIs, multi ? "of_" : nullptr);
    // The links are counted for as long as the program runs, and the time is what the clock says.
    const auto pin = [](const occ::handle<StepData_StepModel>& model) {
      int lowest = 0;
      for (int pass = 0; pass < 2; ++pass)
        for (int i = 1; i <= model->NbEntities(); ++i) {
          const auto link = occ::down_cast<StepRepr_NextAssemblyUsageOccurrence>(model->Value(i));
          if (link.IsNull()) continue;
          const int id = link->Id()->IntegerValue();
          if (pass == 0) lowest = lowest == 0 ? id : std::min(lowest, id);
          else link->SetId(new TCollection_HAsciiString(id - lowest + 1));
        }
      APIHeaderSection_MakeHeader header(model);
      header.SetTimeStamp(new TCollection_HAsciiString("2026-12-25T12:00:00"));
    };
    pin(writer.ChangeWriter().Model());
    text = step::text(writer.ChangeWriter().Model());
    std::map<std::string, std::string> all;
    for (NCollection_DataMap<TCollection_AsciiString, occ::handle<STEPCAFControl_ExternFile>>::Iterator it(writer.ExternFiles());
         it.More(); it.Next()) {
      const auto model = occ::down_cast<StepData_StepModel>(it.Value()->GetWS()->Model());
      pin(model);
      all[it.Key().ToCString()] = step::text(model);
    }
    for (const auto& f : all) files += (files.empty() ? "" : ",") + json(f.first) + ":" + json(f.second);
  } catch (const Standard_Failure& e) {
    error = json(e.what());
  }
  std::string line = "{\"seed\":" + std::to_string(seed) + ",\"shapes\":" + json(brep) + ",\"steps\":[" + join(steps) +
                     "],\"schema\":" + std::to_string(params.WriteSchema) + ",\"unit\":" + std::to_string(params.WriteUnit) +
                     ",\"names\":" + (params.WriteSubshapeNames ? "true" : "false") +
                     ",\"pcurves\":" + (params.WriteSurfaceCurMode ? "true" : "false") + ",\"multi\":" + (multi ? "true" : "false") + (some ? ",\"only\":[" + only + "]" : std::string()) +
                     (without ? ",\"without\":" + std::to_string(without) : std::string()) +
                     ",\"document\":" + tree(doc) + ",\"error\":" + error + ",\"text\":" + json(text) + ",\"files\":{" + files + "}";
  XCAFApp_Application::GetApplication()->Close(doc);
  Interface_Static::SetIVal("read.stepcaf.subshapes.name", params.WriteSubshapeNames ? 1 : 0);
  line += ",\"tree\":" + (error == "null" ? read("main.stp", text, 0.) : std::string("null"));
  return line + "}";
}

// Each case in a process of its own: OCCT crashes at some, a hidden component without a colour whose product has none either,
// and at damaged files.
template <class Case>
static bool apart(oracle::Out& out, const std::string& name, const Case& make_it) {
  std::fflush(stdout);
  const pid_t child = fork();
  if (child == 0) {
    alarm(60);
    out.case_(make_it());
    std::fflush(stdout);
    _exit(0);
  }
  int status = 0;
  waitpid(child, &status, 0);
  if (status == 0) out.first = false;
  else std::fprintf(stderr, "%s: OCCT ended with %d\n", name.c_str(), status);
  return status == 0;
}

int main(int argc, char** argv) {
  Message::DefaultMessenger()->ChangePrinters().Clear();
  oracle::Out out;
  out.begin("step_caf");
  if (argc > 1 && std::strcmp(argv[1], "read") == 0) {
    const STEPCAFControl_Reader first;  // The parameter is there once there was a reader.
    Interface_Static::SetIVal("read.stepcaf.subshapes.name", 1);
    for (int i = 2; i < argc; ++i) {
      std::ifstream file(argv[i], std::ios::binary);
      std::stringstream text;
      text << file.rdbuf();
      const std::string all = text.str();
      const std::string name = std::string(argv[i]).substr(std::string(argv[i]).rfind('/') + 1);
      apart(out, name, [&] {
        return "{\"file\":" + json(name) + ",\"text\":" + step::bytes(all) + ",\"tree\":" + read("main.stp", all, 0.) + "}";
      });
    }
  } else {
    const int first = argc > 1 ? std::atoi(argv[1]) : 1, last = argc > 2 ? std::atoi(argv[2]) : 60;
    odd = argc > 3 && std::strcmp(argv[3], "odd") == 0;
    const bool modes = argc > 3 && std::strcmp(argv[3], "modes") == 0;
    some = argc > 3 && !odd && !modes;
    for (int seed = first; seed <= last; ++seed) {
      const std::string name = "seed " + std::to_string(seed);
      without = modes ? 1 + seed % 15 : 0;
      if (apart(out, name, [&] { return make(seed); })) continue;
      only_steps = true;
      apart(out, name, [&] { return make(seed); });
      only_steps = false;
    }
  }
  out.end();
}
