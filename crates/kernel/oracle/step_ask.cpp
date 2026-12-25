// What STEPConstruct finds in files: units, styles, colours, other files, properties for a check. And what it adds to them.
//
//   step_ask FILE ...      one case for each file: {"input":TEXT,"found":{...},"written":[TEXT,TEXT]}
//
// Entities are given by their number in the model. "found" or "written" is null where OCCT crashed.
#include <cstdio>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

#include <sys/wait.h>
#include <unistd.h>

#include <Interface_EntityIterator.hxx>
#include <Interface_Graph.hxx>
#include <Interface_InterfaceModel.hxx>
#include <Message.hxx>
#include <Message_Messenger.hxx>
#include <Message_Printer.hxx>
#include <Quantity_Color.hxx>
#include <Quantity_ColorRGBA.hxx>
#include <STEPConstruct_ExternRefs.hxx>
#include <STEPConstruct_RenderingProperties.hxx>
#include <STEPConstruct_Styles.hxx>
#include <STEPConstruct_UnitContext.hxx>
#include <STEPConstruct_ValidationProps.hxx>
#include <STEPControl_Reader.hxx>
#include <StepBasic_DocumentFile.hxx>
#include <StepBasic_ProductDefinition.hxx>
#include <StepData_StepModel.hxx>
#include <StepGeom_GeomRepContextAndGlobUnitAssCtxAndGlobUncertaintyAssCtx.hxx>
#include <StepGeom_GeometricRepresentationContextAndGlobalUnitAssignedContext.hxx>
#include <StepRepr_GlobalUncertaintyAssignedContext.hxx>
#include <StepRepr_GlobalUnitAssignedContext.hxx>
#include <StepRepr_NextAssemblyUsageOccurrence.hxx>
#include <StepRepr_PropertyDefinition.hxx>
#include <StepRepr_PropertyDefinitionRepresentation.hxx>
#include <StepRepr_Representation.hxx>
#include <StepRepr_RepresentationItem.hxx>
#include <StepShape_ShapeDefinitionRepresentation.hxx>
#include <StepVisual_Colour.hxx>
#include <StepVisual_StyledItem.hxx>
#include <TCollection_HAsciiString.hxx>
#include <XSControl_WorkSession.hxx>
#include <gp_Pnt.hxx>

#include "oracle.hxx"
#include "step_common.hxx"

using oracle::num;

// Bytes as characters of the same number, for text that is no UTF-8.
static std::string bytes(const std::string& text) {
  std::string out = "\"";
  for (const char c : text) {
    const unsigned char b = static_cast<unsigned char>(c);
    if (b < 32 || b > 126 || c == '"' || c == '\\') {
      char hex[8];
      std::snprintf(hex, sizeof hex, "\\u%04x", b);
      out += hex;
    } else {
      out += c;
    }
  }
  return out + "\"";
}

struct List {
  std::string text;
  void add(const std::string& item) { text += (text.empty() ? "" : ",") + item; }
  std::string str() const { return "[" + text + "]"; }
};

static std::string found(const occ::handle<XSControl_WorkSession>& ws) {
  const auto model = ws->Model();
  const auto number = [&](const occ::handle<Standard_Transient>& e) { return std::to_string(model->Number(e)); };
  StepData_Factors factors;
  factors.SetCascadeUnit(1.);

  List units, colours, styles, roots, hidden, refs, props, users;
  for (int i = 1; i <= model->NbEntities(); ++i) {
    const occ::handle<Standard_Transient> e = model->Value(i);
    occ::handle<StepRepr_GlobalUnitAssignedContext> of;
    occ::handle<StepRepr_GlobalUncertaintyAssignedContext> tolerance;
    if (const auto c = occ::down_cast<StepGeom_GeometricRepresentationContextAndGlobalUnitAssignedContext>(e))
      of = c->GlobalUnitAssignedContext();
    if (const auto c = occ::down_cast<StepGeom_GeomRepContextAndGlobUnitAssCtxAndGlobUncertaintyAssCtx>(e)) {
      of = c->GlobalUnitAssignedContext();
      tolerance = c->GlobalUncertaintyAssignedContext();
    }
    if (!of.IsNull()) {
      STEPConstruct_UnitContext u;
      const int s1 = u.ComputeFactors(of, factors), s2 = tolerance.IsNull() ? 0 : u.ComputeTolerance(tolerance);
      units.add("[" + std::to_string(i) + "," + std::to_string(s1) + "," + std::to_string(s2) + "," + num(u.LengthFactor()) + "," +
                num(u.PlaneAngleFactor()) + "," + num(u.SolidAngleFactor()) + "," + num(u.AreaFactor()) + "," +
                num(u.VolumeFactor()) + "," + (u.HasUncertainty() ? num(u.Uncertainty()) : "null") + "," +
                std::to_string(u.LengthDone() + 2 * u.PlaneAngleDone() + 4 * u.SolidAngleDone() + 8 * u.AreaDone() +
                               16 * u.VolumeDone()) + "]");
    }
    if (const auto c = occ::down_cast<StepVisual_Colour>(e)) {
      Quantity_Color q(Quantity_NOC_WHITE);
      std::string text;
      try {
        const bool is = STEPConstruct_Styles::DecodeColor(c, q);
        text = is ? oracle::arr({q.Red(), q.Green(), q.Blue()}) : "null";
      } catch (const Standard_Failure&) {
        text = "\"raised\"";
      }
      colours.add("[" + std::to_string(i) + "," + text + "]");
    }
    if (e->IsKind(STANDARD_TYPE(StepBasic_ProductDefinition))) {
      List all;
      for (Interface_EntityIterator it = ws->Graph().TypedSharings(e, STANDARD_TYPE(StepShape_ShapeDefinitionRepresentation));
           it.More(); it.Next())
        all.add(number(it.Value()));
      users.add("[" + std::to_string(i) + "," + all.str() + "]");
    }
  }

  STEPConstruct_Styles tool(ws);
  const bool any = tool.LoadStyles();
  for (int i = 1; i <= tool.NbRootStyles(); ++i) roots.add(number(tool.RootStyle(i)));
  for (int i = 1; i <= tool.NbStyles(); ++i) {
    occ::handle<StepVisual_Colour> surface, boundary, curve;
    STEPConstruct_RenderingProperties r;
    bool component = false;
    std::string text;
    try {
      const bool is = tool.GetColors(tool.Style(i), surface, boundary, curve, r, component);
      const Quantity_ColorRGBA c = r.GetRGBAColor();
      text = std::string(is ? "true" : "false") + "," + (component ? "true" : "false") + "," + number(surface) + "," +
             number(boundary) + "," + number(curve) + "," + (r.IsDefined() ? "true" : "false") + "," +
             oracle::arr({c.GetRGB().Red(), c.GetRGB().Green(), c.GetRGB().Blue(), c.Alpha()});
    } catch (const Standard_Failure&) {
      text = "\"raised\"";
    }
    styles.add("[" + number(tool.Style(i)) + "," + text + "]");
  }
  occ::handle<NCollection_HSequence<occ::handle<Standard_Transient>>> invisible;
  if (tool.LoadInvisStyles(invisible))
    for (int i = 1; i <= invisible->Length(); ++i) hidden.add(number(invisible->Value(i)));

  STEPConstruct_ExternRefs other(ws);
  other.LoadExternRefs();
  for (int i = 1; i <= other.NbExternRefs(); ++i) {
    const char* name = other.FileName(i);
    const auto format = other.Format(i);
    refs.add("[" + bytes(name ? name : "") + "," + number(other.ProdDef(i)) + "," + number(other.DocFile(i)) + "," +
             (format.IsNull() ? std::string("null") : bytes(format->ToCString())) + "]");
  }

  STEPConstruct_ValidationProps check(ws);
  NCollection_Sequence<occ::handle<Standard_Transient>> list;
  check.LoadProps(list);
  for (int i = 1; i <= list.Length(); ++i) {
    const auto pdr = occ::down_cast<StepRepr_PropertyDefinitionRepresentation>(list(i));
    const auto pd = pdr->Definition().PropertyDefinition();
    const auto rep = pdr->UsedRepresentation();
    List items;
    for (int k = 1; !rep.IsNull() && k <= rep->NbItems(); ++k) {
      const auto item = rep->ItemsValue(k);
      if (item.IsNull()) continue;
      double value = 0.;
      bool area = false;
      gp_Pnt p;
      if (check.GetPropReal(item, value, area, factors)) items.add("[" + num(value) + "," + (area ? "true" : "false") + "]");
      else if (check.GetPropPnt(item, rep->ContextOfItems(), p, factors)) items.add(oracle::arr({p.X(), p.Y(), p.Z()}));
      else items.add("null");
    }
    props.add("[" + number(pdr) + "," + (pd.IsNull() ? "0,0" : number(check.GetPropPD(pd)) + "," + number(check.GetPropNAUO(pd))) +
              "," + items.str() + "]");
  }
  return "{\"units\":" + units.str() + ",\"colours\":" + colours.str() + ",\"any\":" + (any ? "true" : "false") + ",\"styles\":" +
         styles.str() + ",\"roots\":" + roots.str() + ",\"hidden\":" + hidden.str() + ",\"refs\":" + refs.str() + ",\"props\":" +
         props.str() + ",\"users\":" + users.str() + "}";
}

// The file with a reference to another one for each of its products.
static std::string written(const occ::handle<XSControl_WorkSession>& ws, bool ap203) {
  const auto model = occ::down_cast<StepData_StepModel>(ws->Model());
  STEPConstruct_ExternRefs refs(ws);
  std::vector<occ::handle<StepBasic_ProductDefinition>> products;
  for (int i = 1; i <= model->NbEntities(); ++i)
    if (const auto pd = occ::down_cast<StepBasic_ProductDefinition>(model->Value(i))) products.push_back(pd);
  for (size_t i = 0; i < products.size() && i < 3; ++i)
    refs.AddExternRef(("part " + std::to_string(i) + ".stp").c_str(), products[i], ap203 ? "STEP AP203" : (i == 1 ? "" : "STEP AP214"));
  refs.WriteExternRefs(ap203 ? 3 : 4);
  return bytes(step::text(model));
}

// Runs `part` in a process of its own. "null" where that ends badly.
template <class Part>
static std::string apart(const Part& part) {
  int ends[2];
  if (pipe(ends) != 0) return "null";
  std::fflush(stdout);
  const pid_t child = fork();
  if (child == 0) {
    alarm(5);  // TypedSharings may go round for ever.
    close(ends[0]);
    std::string text;
    try {
      text = part();
    } catch (const Standard_Failure&) {
      text = "null";
    }
    for (size_t at = 0; at < text.size();) {
      const ssize_t n = write(ends[1], text.data() + at, text.size() - at);
      if (n <= 0) _exit(1);
      at += static_cast<size_t>(n);
    }
    _exit(0);
  }
  close(ends[1]);
  std::string text;
  char buffer[65536];
  for (ssize_t n; (n = read(ends[0], buffer, sizeof buffer)) > 0;) text.append(buffer, static_cast<size_t>(n));
  close(ends[0]);
  int status = 0;
  waitpid(child, &status, 0);
  return status == 0 ? text : "null";
}

int main(int argc, char** argv) {
  Message::DefaultMessenger()->ChangePrinters().Clear();
  STEPControl_Reader keep;
  oracle::Out out;
  out.begin("step_ask");
  for (int i = 1; i < argc; ++i) {
    std::ifstream file(argv[i], std::ios::binary);
    std::stringstream text;
    text << file.rdbuf();
    const auto ask = [&](const auto& what) {
      return apart([&] {
        STEPControl_Reader reader;
        std::istringstream in(text.str());
        if (reader.ReadStream("main.stp", in) != IFSelect_RetDone) return std::string("null");
        reader.WS()->ComputeGraph(true);
        return what(reader.WS());
      });
    };
    const std::string a = ask([](const auto& ws) { return found(ws); });
    const std::string b = ask([](const auto& ws) { return written(ws, false); });
    const std::string c = ask([](const auto& ws) { return written(ws, true); });
    if (a == "null" && b == "null" && c == "null") continue;
    out.case_("{\"input\":" + bytes(text.str()) + ",\"found\":" + a + ",\"written\":[" + b + "," + c + "]}");
  }
  out.end();
}
