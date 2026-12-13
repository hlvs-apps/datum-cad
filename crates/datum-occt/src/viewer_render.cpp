// Offscreen pictures through OCCT's own renderer: `OcctCtx::render_shaded` (one part, a
// colour per solid) and `render_ids` (a colour per face, which a legend can name). Both share
// one setup, so a picture looks the same whoever asks for it.

#include "src/viewer.h"

#include "datum-occt/src/viewer.rs.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <mutex>
#include <set>
#include <stdexcept>

#include <AIS_InteractiveContext.hxx>
#include <AIS_Shape.hxx>
#include <Aspect_DisplayConnection.hxx>
#if defined(DATUM_RENDER_XW)
#include <Xw_Window.hxx>
#else
#include <Aspect_NeutralWindow.hxx>
#endif
#include <BRepBndLib.hxx>
#include <BRep_Tool.hxx>
#include <Bnd_Box.hxx>
#include <Graphic3d_ArrayOfPolylines.hxx>
#include <Graphic3d_ArrayOfTriangles.hxx>
#include <Graphic3d_AspectFillArea3d.hxx>
#include <Graphic3d_AspectLine3d.hxx>
#include <Graphic3d_Camera.hxx>
#include <Graphic3d_ClipPlane.hxx>
#include <Graphic3d_Group.hxx>
#include <Graphic3d_SequenceOfHClipPlane.hxx>
#include <Graphic3d_Structure.hxx>
#include <Image_PixMap.hxx>
#include <OpenGl_GraphicDriver.hxx>
#include <Prs3d_Drawer.hxx>
#include <Prs3d_LineAspect.hxx>
#include <Prs3d_ShadingAspect.hxx>
#include <Quantity_Color.hxx>
#include <Standard_Failure.hxx>
#include <TopExp.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <V3d_TypeOfOrientation.hxx>
#include <V3d_View.hxx>
#include <V3d_Viewer.hxx>

namespace datum_occt {

namespace {

// V3d / OpenGl is NOT thread-safe: it drives a single process GL context and touches OCCT
// graphic-driver global state, and a second concurrent render WILL fault the context. Every
// render holds this lock.
std::mutex& render_mutex() {
  static std::mutex m;
  return m;
}

// The ONE X display connection every render uses, opened by the first render and kept
// for the life of the process (only ever touched under `render_mutex`). A render used
// to open its own connection and close it again: Xvfb as `xvfb-run` starts it (no
// `-noreset`) RESETS the server when its last client disconnects, so the NEXT render's
// connect could land in that reset window and fail with "Can not connect to the server"
// (the intermittent second-render failure of the parallel test run). A connection that
// stays open never lets the server reset under us, and saves a connect per render.
// The Rust side (`display.rs`) passes `name` — `DISPLAY`, or the display of the private
// Xvfb it started for this process (`-terminate`, `-auth`: this connection presents its
// cookie, `set_x_authorization`), which `display.rs` itself keeps connected until exit.
// If opening fails (no server), the handle stays null — that render reports the error
// and the next one tries again. The handle is deliberately never destroyed: closing the
// display from a static destructor during exit() would run the GL library's close-display
// hook in whatever state exit has left it; the OS closes the socket.
const Handle(Aspect_DisplayConnection)& render_display(const std::string& name) {
  static Handle(Aspect_DisplayConnection)* const disp = new Handle(Aspect_DisplayConnection)();
  if (disp->IsNull()) {
#if defined(DATUM_RENDER_XW)
    *disp = new Aspect_DisplayConnection(TCollection_AsciiString(name.c_str()));
#else
    // No X11 here (macOS renders through Cocoa / CGL): OCCT's placeholder connection, and
    // the Rust side passes no display name (`render_uses_x11`).
    (void)name;
    *disp = new Aspect_DisplayConnection();
#endif
  }
  return *disp;
}

void require_finite(const gp_XYZ& v, const char* what) {
  if (!std::isfinite(v.X()) || !std::isfinite(v.Y()) || !std::isfinite(v.Z())) {
    throw std::runtime_error(std::string(what) + " must be finite");
  }
}

void require_view(const gp_XYZ& dir, const gp_XYZ& up, std::size_t w, std::size_t hgt) {
  require_finite(dir, "the view direction");
  if (dir.Modulus() < 1e-9) {
    throw std::runtime_error("the view direction is degenerate (zero length)");
  }
  require_finite(up, "the page-up direction");
  if (w == 0 || hgt == 0) {
    throw std::runtime_error("the raster size must be positive");
  }
}

// A white, orthographic, offscreen view of `w` x `hgt` pixels. `flat`: what is drawn keeps its
// exact colour (no light, no colour-space conversion).
struct Offscreen {
  Handle(V3d_Viewer) viewer;
  Handle(V3d_View) view;

  Offscreen(const std::string& display, std::size_t w, std::size_t hgt, bool flat) {
    // V3d_View::ToPixMap renders into an FBO, so the window only has to carry the GL
    // context; it is never mapped, and the buffers are never swapped.
    //
    // On X11 the window must be a REAL X window: this OCCT is built for GLX, which reads
    // the native window's attributes, so a sizeless Aspect_NeutralWindow (native handle
    // 0) fails with "BadWindow (X_GetWindowAttributes)" even under Xvfb. The driver is
    // initialized up front so it picks the GLX FB config and publishes the matching
    // visual on the display connection, which the Xw_Window is then created with.
    const Handle(Aspect_DisplayConnection)& disp = render_display(display);
    Handle(OpenGl_GraphicDriver) driver = new OpenGl_GraphicDriver(disp, Standard_True);
    driver->ChangeOptions().buffersNoSwap = Standard_True;
    driver->ChangeOptions().sRGBDisable = flat;
    viewer = new V3d_Viewer(driver);
    viewer->SetDefaultLights();
    viewer->SetLightOn();
    view = viewer->CreateView();
#if defined(DATUM_RENDER_XW)
    Handle(Xw_Window) win =
        new Xw_Window(disp, "datum render", 0, 0, static_cast<Standard_Integer>(w),
                      static_cast<Standard_Integer>(hgt));
    win->SetVirtual(Standard_True);
#else
    Handle(Aspect_NeutralWindow) win = new Aspect_NeutralWindow();
    win->SetSize(static_cast<Standard_Integer>(w), static_cast<Standard_Integer>(hgt));
#endif
    view->SetWindow(win);
    if (view->Window().IsNull()) {
      throw std::runtime_error("could not set the offscreen window");
    }
    // A WHITE background so the render composites cleanly into the white drawing sheet.
    view->SetBackgroundColor(Quantity_Color(Quantity_NOC_WHITE));
    // An ORTHOGRAPHIC camera — a technical drawing is parallel-projected, not perspective.
    view->Camera()->SetProjectionType(Graphic3d_Camera::Projection_Orthographic);
    if (flat) {
      view->SetShadingModel(Graphic3d_TypeOfShadingModel_Unlit);
      view->ChangeRenderingParams().NbMsaaSamples = 0;
      view->ChangeRenderingParams().IsAntialiasingEnabled = Standard_False;
    }
  }

  // Put the EYE on the `+eye` side, looking back at the part (the same side as the HLR
  // projector — `draw::ViewDir` relies on it), page-up `up`. An up along the view makes V3d
  // throw: the standard iso orientation then, so a bad up never aborts the render.
  void look_from(const gp_XYZ& eye, const gp_XYZ& up) {
    try {
      view->SetProj(eye.X(), eye.Y(), eye.Z());
      view->SetUp(up.X(), up.Y(), up.Z());
    } catch (const Standard_Failure&) {
      view->SetProj(V3d_XposYnegZpos);
    }
  }

  // Draw, and read the picture as `w * hgt * 3` RGB bytes, row-major, TOP-DOWN.
  std::vector<std::uint8_t> shoot(std::size_t w, std::size_t hgt) {
    view->Redraw();
    // OCCT may hand back an RGBA buffer although RGB is asked for, so every pixel is read
    // through PixelColor: the channel count / row stride never leak into the output.
    Image_PixMap pix;
    if (!pix.InitZero(Image_Format_RGB, w, hgt)) {
      throw std::runtime_error("could not allocate the pixel buffer");
    }
    if (!view->ToPixMap(pix, static_cast<Standard_Integer>(w),
                        static_cast<Standard_Integer>(hgt))) {
      throw std::runtime_error("ToPixMap failed (offscreen GL render)");
    }
    auto to_byte = [](double f) -> std::uint8_t {
      if (f <= 0.0) return 0;
      if (f >= 1.0) return 255;
      return static_cast<std::uint8_t>(f * 255.0 + 0.5);
    };
    std::vector<std::uint8_t> out;
    out.reserve(w * hgt * 3);
    for (std::size_t y = 0; y < hgt; ++y) {
      for (std::size_t x = 0; x < w; ++x) {
        const Quantity_Color c = pix.PixelColor(static_cast<Standard_Integer>(x),
                                                static_cast<Standard_Integer>(y))
                                     .GetRGB();
        out.push_back(to_byte(c.Red()));
        out.push_back(to_byte(c.Green()));
        out.push_back(to_byte(c.Blue()));
      }
    }
    return out;
  }
};

rust::Vec<std::uint8_t> to_rust(const std::vector<std::uint8_t>& bytes) {
  rust::Vec<std::uint8_t> out;
  out.reserve(bytes.size());
  for (std::uint8_t b : bytes) {
    out.push_back(b);
  }
  return out;
}

}  // namespace

rust::Vec<std::uint8_t> OcctCtx::render_shaded(std::size_t h, double dx, double dy,
                                               double dz, double ux, double uy,
                                               double uz, std::size_t w,
                                               std::size_t hgt, rust::Str display) {
  const std::lock_guard<std::mutex> lock(render_mutex());
  try {
    const gp_XYZ eye(dx, dy, dz), up(ux, uy, uz);
    require_view(eye, up, w, hgt);
    if (at(h).IsNull()) {
      throw std::runtime_error("base solid is null");
    }
    // AIS meshes what it draws in place: a copy, so a later export of this shape does not
    // find the picture's triangles.
    const TopoDS_Shape shape = private_operand(at(h), "render_shaded");

    Offscreen scene(std::string(display), w, hgt, /*flat=*/false);
    Handle(AIS_InteractiveContext) ctx = new AIS_InteractiveContext(scene.viewer);

    // A small fixed palette of soft hues, indexed by SOLID ORDER, so a single part shows
    // one color and a 2-gear compound shows two. Fixed + deterministic per machine.
    static const Quantity_Color PALETTE[] = {
        Quantity_Color(0.62, 0.71, 0.86, Quantity_TOC_RGB),  // soft blue
        Quantity_Color(0.86, 0.71, 0.62, Quantity_TOC_RGB),  // soft tan
        Quantity_Color(0.70, 0.84, 0.66, Quantity_TOC_RGB),  // soft green
        Quantity_Color(0.86, 0.66, 0.72, Quantity_TOC_RGB),  // soft rose
        Quantity_Color(0.80, 0.78, 0.60, Quantity_TOC_RGB),  // soft gold
        Quantity_Color(0.72, 0.66, 0.84, Quantity_TOC_RGB),  // soft violet
    };
    const std::size_t PALETTE_N = sizeof(PALETTE) / sizeof(PALETTE[0]);

    // Collect the solids in stable TopExp order (the color/order key). If the shape has
    // none (a bare face / shell / mesh import), display the shape itself as a single AIS.
    std::vector<TopoDS_Shape> solids;
    for (TopExp_Explorer ex(shape, TopAbs_SOLID); ex.More(); ex.Next()) {
      solids.push_back(ex.Current());
    }
    if (solids.empty()) {
      solids.push_back(shape);
    }
    for (std::size_t i = 0; i < solids.size(); ++i) {
      Handle(AIS_Shape) ais = new AIS_Shape(solids[i]);
      ais->SetColor(PALETTE[i % PALETTE_N]);
      ais->SetDisplayMode(AIS_Shaded);
      // Draw crisp BLACK face-boundary edges over the shaded surface so the render reads
      // as a clean technical view (edges + shading registered in ONE pass).
      ais->Attributes()->SetFaceBoundaryDraw(Standard_True);
      Handle(Prs3d_LineAspect) la =
          new Prs3d_LineAspect(Quantity_NOC_BLACK, Aspect_TOL_SOLID, 1.0);
      ais->Attributes()->SetFaceBoundaryAspect(la);
      ctx->Display(ais, Standard_False);
    }

    scene.look_from(eye, up);
    scene.view->FitAll(0.05, Standard_False);
    return to_rust(scene.shoot(w, hgt));
  } catch (const Standard_Failure& e) {
    throw std::runtime_error(std::string("OCCT render_shaded: ") + e.GetMessageString());
  } catch (const std::exception& e) {
    throw std::runtime_error(std::string("render_shaded: ") + e.what());
  } catch (...) {
    throw std::runtime_error("OCCT render_shaded: unknown C++ exception");
  }
}

namespace {

using Rgb = std::array<std::uint8_t, 3>;

const Rgb BACKGROUND{255, 255, 255};
// The cut surface of a shape with a colour per face in a shaded picture.
const Rgb CUT_GREY{150, 150, 150};

Quantity_Color color_of(const Rgb& c) {
  return Quantity_Color(c[0] / 255.0, c[1] / 255.0, c[2] / 255.0, Quantity_TOC_sRGB);
}

// One closed body (or an open rest) of an item: its faces by ordinal, and whether it uses a
// face the other way round than the shape's face map lists it.
struct Body {
  std::vector<std::pair<std::uint32_t, bool>> faces;
  std::vector<std::uint32_t> edges;
  bool closed = false;
};

Body body_of(const TopoDS_Shape& s, TopAbs_ShapeEnum avoid, const Tessellation& t, bool closed) {
  Body b;
  b.closed = closed;
  std::set<std::uint32_t> edges;
  for (TopExp_Explorer ex(s, TopAbs_FACE, avoid); ex.More(); ex.Next()) {
    const int k = t.faces.FindIndex(ex.Current());
    if (k < 1) {
      throw std::runtime_error("a face is missing from the shape's face map");
    }
    b.faces.emplace_back(static_cast<std::uint32_t>(k - 1),
                         ex.Current().Orientation() != t.faces(k).Orientation());
    for (TopExp_Explorer ee(ex.Current(), TopAbs_EDGE); ee.More(); ee.Next()) {
      edges.insert(static_cast<std::uint32_t>(t.edges.FindIndex(ee.Current()) - 1));
    }
  }
  b.edges.assign(edges.begin(), edges.end());
  return b;
}

// The solids of `shape`, the shells outside any solid, and the faces outside any shell: OCCT
// fills a cut by counting the surfaces in front of it, which holds per closed body.
std::vector<Body> bodies_of(const TopoDS_Shape& shape, const Tessellation& t) {
  std::vector<Body> out;
  for (TopExp_Explorer ex(shape, TopAbs_SOLID); ex.More(); ex.Next()) {
    out.push_back(body_of(ex.Current(), TopAbs_SHAPE, t, true));
  }
  for (TopExp_Explorer ex(shape, TopAbs_SHELL, TopAbs_SOLID); ex.More(); ex.Next()) {
    out.push_back(body_of(ex.Current(), TopAbs_SHAPE, t, BRep_Tool::IsClosed(ex.Current())));
  }
  Body loose = body_of(shape, TopAbs_SHELL, t, false);
  if (!loose.faces.empty()) {
    out.push_back(std::move(loose));
  }
  return out;
}

// The triangles of `b`, every vertex with the colour of its face.
Handle(Graphic3d_ArrayOfTriangles) triangles_of(const Body& b, const Tessellation& t,
                                                const std::vector<Rgb>& colors, bool flat) {
  std::size_t points = 0, tris = 0;
  for (const auto& f : b.faces) {
    points += t.first_point[f.first + 1] - t.first_point[f.first];
    tris += t.first_tri[f.first + 1] - t.first_tri[f.first];
  }
  Handle(Graphic3d_ArrayOfTriangles) array = new Graphic3d_ArrayOfTriangles(
      static_cast<int>(points), static_cast<int>(3 * tris),
      Graphic3d_ArrayFlags_VertexNormal | Graphic3d_ArrayFlags_VertexColor);
  int base = 1;  // the array's vertices and edges count from 1
  for (const auto& [f, flipped] : b.faces) {
    const Rgb& c = colors.size() == 1 ? colors[0] : colors[f];
    // A flat picture writes these bytes to the pixels as they are. Light is computed in
    // linear colour.
    Graphic3d_Vec4ub byte(c[0], c[1], c[2], 255);
    if (!flat) {
      const Quantity_Color q = color_of(c);
      auto to_byte = [](double v) { return static_cast<Standard_Byte>(v * 255.0 + 0.5); };
      byte.SetValues(to_byte(q.Red()), to_byte(q.Green()), to_byte(q.Blue()), 255);
    }
    const std::uint32_t p0 = t.first_point[f], p1 = t.first_point[f + 1];
    for (std::uint32_t i = p0; i < p1; ++i) {
      const gp_XYZ n = flipped ? t.normals[i].Reversed() : t.normals[i];
      const int at = array->AddVertex(gp_Pnt(t.points[i]), gp_Dir(n));
      array->SetVertexColor(at, byte);
    }
    for (std::uint32_t i = t.first_tri[f]; i < t.first_tri[f + 1]; ++i) {
      std::array<int, 3> v;
      for (int k = 0; k < 3; ++k) {
        v[k] = base + static_cast<int>(t.tris[i][k] - p0);
      }
      if (flipped) {
        std::swap(v[1], v[2]);
      }
      array->AddEdges(v[0], v[1], v[2]);
    }
    base += static_cast<int>(p1 - p0);
  }
  return array;
}

Handle(Graphic3d_ArrayOfPolylines) borders_of(const Body& b, const Tessellation& t) {
  std::size_t points = 0, lines = 0;
  for (std::uint32_t e : b.edges) {
    points += t.edge_points[e].size();
    lines += t.edge_points[e].empty() ? 0 : 1;
  }
  if (lines == 0) {
    return Handle(Graphic3d_ArrayOfPolylines)();
  }
  Handle(Graphic3d_ArrayOfPolylines) array = new Graphic3d_ArrayOfPolylines(
      static_cast<int>(points), static_cast<int>(lines));
  for (std::uint32_t e : b.edges) {
    if (!t.edge_points[e].empty()) {
      array->AddBound(static_cast<int>(t.edge_points[e].size()));
      for (const gp_XYZ& p : t.edge_points[e]) {
        array->AddVertex(gp_Pnt(p));
      }
    }
  }
  return array;
}

gp_XYZ vec(const std::array<double, 3>& v) { return gp_XYZ(v[0], v[1], v[2]); }

}  // namespace

std::unique_ptr<PictureMeshes> new_picture_meshes() { return std::make_unique<PictureMeshes>(); }

double picture_deflection(const OcctCtx& ctx, rust::Slice<const std::size_t> handles,
                          const RenderViewRaw& view, std::size_t w, std::size_t hgt) {
  try {
    require_view(vec(view.direction), vec(view.up), w, hgt);
    if (handles.empty()) {
      throw std::runtime_error("nothing to draw");
    }
    if (view.framed) {
      require_finite(vec(view.center), "the frame's centre");
      if (!std::isfinite(view.height) || !(view.height > 0.0)) {
        throw std::runtime_error("the frame's height must be positive and finite");
      }
    }
    if (view.clipped) {
      require_finite(vec(view.normal), "the cut plane's normal");
      if (!(vec(view.normal).Modulus() > 1e-9) || !std::isfinite(view.offset)) {
        throw std::runtime_error("the cut plane is degenerate");
      }
    }
    Bnd_Box box;
    for (std::size_t h : handles) {
      BRepBndLib::Add(ctx.at(h), box, /*useTriangulation=*/Standard_False);
    }
    if (box.IsVoid()) {
      throw std::runtime_error("the shapes have no extent");
    }
    // Half a pixel, so a circle looks round at any zoom. In steps of four from a view of
    // everything, so that the views around a machine share its meshes.
    double height = 0.3 * std::sqrt(box.SquareExtent());
    while (view.framed && height > view.height) {
      height /= 4.0;
    }
    return std::max(0.005, 0.5 * height / static_cast<double>(hgt));
  } catch (...) {
    throw std::runtime_error(std::string("render_ids: ") + kernel_error("render_ids"));
  }
}

void picture_mesh(const OcctCtx& ctx, const PictureMeshes& meshes, std::size_t h,
                  double deflection) {
  try {
    const std::pair<std::size_t, double> key(h, deflection);
    {
      const std::lock_guard<std::mutex> hold(meshes.lock);
      if (meshes.kept.count(key) != 0) {
        return;
      }
    }
    auto mesh = std::make_shared<Tessellation>();
    tessellate(ctx.at(h), deflection, *mesh);
    const std::lock_guard<std::mutex> hold(meshes.lock);
    meshes.kept[key] = {std::move(mesh), meshes.pictures};
  } catch (...) {
    throw std::runtime_error(std::string("render_ids: ") + kernel_error("render_ids"));
  }
}

rust::Vec<std::uint8_t> render_ids(const OcctCtx& ctx, const PictureMeshes& meshes,
                                   rust::Slice<const std::size_t> handles,
                                   rust::Slice<const std::uint8_t> colors,
                                   rust::Slice<const std::uint32_t> color_counts,
                                   const RenderViewRaw& view, double deflection, std::size_t w,
                                   std::size_t hgt, rust::Str display) {
  const std::lock_guard<std::mutex> lock(render_mutex());
  const std::lock_guard<std::mutex> hold(meshes.lock);
  try {
    const gp_XYZ look = vec(view.direction), up = vec(view.up);
    const double cut_length = view.clipped ? vec(view.normal).Modulus() : 1.0;
    const gp_XYZ cut_normal = vec(view.normal) / cut_length;
    const double cut_offset = view.offset / cut_length;
    const std::uint64_t picture = ++meshes.pictures;

    Offscreen scene(std::string(display), w, hgt, view.flat);
    std::set<Rgb> drawn{BACKGROUND};
    std::size_t next_color = 0;
    for (std::size_t i = 0; i < handles.size(); ++i) {
      const auto found = meshes.kept.find({handles[i], deflection});
      if (found == meshes.kept.end()) {
        throw std::runtime_error("a shape was not meshed");
      }
      found->second.used = picture;
      const Tessellation& t = *found->second.mesh;
      std::vector<Rgb> own;
      for (std::uint32_t k = 0; k < color_counts[i]; ++k, next_color += 3) {
        own.push_back({colors[next_color], colors[next_color + 1], colors[next_color + 2]});
        drawn.insert(own.back());
      }
      if (own.size() != 1 && own.size() != static_cast<std::size_t>(t.faces.Extent())) {
        char msg[128];
        std::snprintf(msg, sizeof msg, "shape %zu has %d faces but %zu colours", i,
                      t.faces.Extent(), own.size());
        throw std::runtime_error(msg);
      }
      // A cut runs through material, where no face is: the shape's colour if it has just
      // one, else a colour that names no face.
      const Rgb cut = own.size() == 1 ? own[0] : view.flat ? BACKGROUND : CUT_GREY;

      // AIS's own material, so shaded parts look as in `render_shaded`; white, because the
      // vertices bring the colour.
      Handle(Prs3d_ShadingAspect) shading = new Prs3d_ShadingAspect();
      shading->SetColor(Quantity_Color(Quantity_NOC_WHITE));
      const Handle(Graphic3d_AspectFillArea3d)& fill = shading->Aspect();
      if (view.flat) {
        fill->SetShadingModel(Graphic3d_TypeOfShadingModel_Unlit);
      }
      for (const Body& b : bodies_of(ctx.at(handles[i]), t)) {
        Handle(Graphic3d_Structure) body =
            new Graphic3d_Structure(scene.viewer->StructureManager());
        Handle(Graphic3d_Group) surface = body->NewGroup();
        surface->SetClosed(b.closed);
        surface->SetGroupPrimitivesAspect(fill);
        surface->AddPrimitiveArray(triangles_of(b, t, own, view.flat));
        if (!view.flat) {
          const Handle(Graphic3d_ArrayOfPolylines) borders = borders_of(b, t);
          if (!borders.IsNull()) {
            Handle(Graphic3d_Group) lines = body->NewGroup();
            lines->SetGroupPrimitivesAspect(new Graphic3d_AspectLine3d(
                Quantity_Color(Quantity_NOC_BLACK), Aspect_TOL_SOLID, 1.0));
            lines->AddPrimitiveArray(borders);
          }
        }
        if (view.clipped) {
          // OCCT keeps the positive side of a plane.
          Handle(Graphic3d_ClipPlane) plane = new Graphic3d_ClipPlane(Graphic3d_Vec4d(
              -cut_normal.X(), -cut_normal.Y(), -cut_normal.Z(), cut_offset));
          Handle(Graphic3d_AspectFillArea3d) cap = new Graphic3d_AspectFillArea3d(*fill);
          cap->SetInteriorColor(color_of(cut));
          plane->SetCappingAspect(cap);
          plane->SetCapping(b.closed);
          Handle(Graphic3d_SequenceOfHClipPlane) planes = new Graphic3d_SequenceOfHClipPlane();
          planes->Append(plane);
          body->SetClipPlanes(planes);
        }
        body->Display();
      }
    }

    // Room for the two ways of colouring each side of a machine, and no more.
    for (auto it = meshes.kept.begin(); it != meshes.kept.end();) {
      it = it->second.used + 8 <= picture ? meshes.kept.erase(it) : std::next(it);
    }

    scene.look_from(look.Reversed(), up);
    if (view.framed) {
      const Handle(Graphic3d_Camera)& camera = scene.view->Camera();
      const gp_Pnt center(vec(view.center));
      camera->SetEyeAndCenter(center.Translated(gp_Vec(look.Normalized() * -view.height)), center);
      // OCCT's scale is the picture's smaller side.
      const double aspect = static_cast<double>(w) / static_cast<double>(hgt);
      camera->SetScale(aspect >= 1.0 ? view.height : view.height * aspect);
    } else {
      scene.view->FitAll(0.05, Standard_False);
    }
    const std::vector<std::uint8_t> rgb = scene.shoot(w, hgt);
    if (view.flat) {
      // The promise a legend relies on, checked on this machine's GL.
      for (std::size_t i = 0; i + 2 < rgb.size(); i += 3) {
        if (drawn.count({rgb[i], rgb[i + 1], rgb[i + 2]}) == 0) {
          char msg[160];
          std::snprintf(msg, sizeof msg,
                        "the renderer drew #%02x%02x%02x, which is not one of the given colours",
                        rgb[i], rgb[i + 1], rgb[i + 2]);
          throw std::runtime_error(msg);
        }
      }
    }
    return to_rust(rgb);
  } catch (const Standard_Failure& e) {
    throw std::runtime_error(std::string("OCCT render_ids: ") + e.GetMessageString());
  } catch (const std::exception& e) {
    throw std::runtime_error(std::string("render_ids: ") + e.what());
  } catch (...) {
    throw std::runtime_error("OCCT render_ids: unknown C++ exception");
  }
}

}  // namespace datum_occt
