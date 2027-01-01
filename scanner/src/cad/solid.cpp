// scanner-solid SIZES.json CAD.step CAD.bin: the solid of a round part from its measured sizes (src/cad/scanner-cad writes them and runs this).
// A program of its own, so that the scanner itself does not load the CAD library (OpenCASCADE). The last word printed is the volume, mm^3.
// CAD.bin, for the page (web/cad.js): "SCCAD01\n", uint32 vertices and triangles, positions, normals (3 float32 each), triangles (3 uint32).
#include <BRepAlgoAPI_Cut.hxx>
#include <BRepAlgoAPI_Fuse.hxx>
#include <BRepBuilderAPI_MakeEdge.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepBuilderAPI_MakePolygon.hxx>
#include <BRepBuilderAPI_MakeWire.hxx>
#include <BRepCheck_Analyzer.hxx>
#include <BRepGProp.hxx>
#include <BRepLib.hxx>
#include <BRepLib_ToolTriangulatedShape.hxx>
#include <BRepMesh_IncrementalMesh.hxx>
#include <BRepOffsetAPI_MakePipeShell.hxx>
#include <BRepPrimAPI_MakeCylinder.hxx>
#include <BRepPrimAPI_MakePrism.hxx>
#include <BRepPrimAPI_MakeRevol.hxx>
#include <BRep_Tool.hxx>
#include <GC_MakeArcOfCircle.hxx>
#include <GProp_GProps.hxx>
#include <GeomAPI_Interpolate.hxx>
#include <Geom2d_Line.hxx>
#include <Geom_CylindricalSurface.hxx>
#include <Message.hxx>
#include <Message_Messenger.hxx>
#include <Message_PrinterOStream.hxx>
#include <STEPControl_Writer.hxx>
#include <ShapeUpgrade_UnifySameDomain.hxx>
#include <Standard_Failure.hxx>
#include <TColgp_HArray1OfPnt.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <iostream>
#include <nlohmann/json.hpp>
#include <stdexcept>
#include <vector>
namespace {
using Json = nlohmann::json;
double volume(const TopoDS_Shape& s) { GProp_GProps g; BRepGProp::VolumeProperties(s, g); return g.Mass(); }
void need(bool ok, const char* what) { if (!ok) throw std::runtime_error(what); }
void near_volume(double is, double should, const char* what) { need(std::abs(is - should) <= 0.01 * should + 0.5, what); }

// The part without teeth and holes: its outline turned around the axis.
TopoDS_Shape turned(const std::vector<double>& edges, const std::vector<double>& tops, double bottom) {
  BRepBuilderAPI_MakePolygon line;
  line.Add(gp_Pnt(0, 0, bottom));
  double expect = 0;
  for (size_t i = 0; i < tops.size(); i++) {
    need(tops[i] > bottom && edges[i + 1] > edges[i], "the outline crosses itself");
    line.Add(gp_Pnt(edges[i], 0, tops[i]));
    line.Add(gp_Pnt(edges[i + 1], 0, tops[i]));
    expect += M_PI * (edges[i + 1] * edges[i + 1] - edges[i] * edges[i]) * (tops[i] - bottom);
  }
  line.Add(gp_Pnt(edges.back(), 0, bottom));
  line.Close();
  const TopoDS_Shape s = BRepPrimAPI_MakeRevol(BRepBuilderAPI_MakeFace(line.Wire()).Face(), gp::OZ()).Shape();
  near_volume(std::abs(volume(s)), expect, "the turned body came out wrong");
  return s;
}

// The ring of teeth from z0 to z1, `teeth` times: one side of a tooth, the tip, the other side, the root.
TopoDS_Shape teeth(const Json& g, double z0, double z1) {
  const int n = g.at("teeth");
  const double twist = g.at("twist"), tip = g.at("tip"), root = g.at("root"), phase = double(g.at("phase")) + twist * z0;
  const std::vector<double> half = g.at("half");   // half the tooth's angle, from root to tip at equal steps
  const auto at = [&](double r, double t) { return gp_Pnt(r * std::cos(t), r * std::sin(t), z0); };
  BRepBuilderAPI_MakeWire wire;
  TopoDS_Vertex first, last;
  double area = 0;
  const int k = int(half.size());
  for (int i = 1; i < k; i++) {
    const double r = root + (tip - root) * (i - 0.5) / (k - 1);
    area += (half[size_t(i)] + half[size_t(i - 1)]) * r * (tip - root) / (k - 1);
  }
  area = n * area + M_PI * root * root;
  for (int i = 0; i < n; i++) {
    const double c = phase + 2 * M_PI * i / n, next = c + 2 * M_PI / n;
    Handle(TColgp_HArray1OfPnt) up = new TColgp_HArray1OfPnt(1, k), down = new TColgp_HArray1OfPnt(1, k);
    for (int j = 0; j < k; j++) {
      const double r = root + (tip - root) * j / (k - 1);
      up->SetValue(j + 1, at(r, c - half[size_t(j)]));
      down->SetValue(k - j, at(r, c + half[size_t(j)]));
    }
    GeomAPI_Interpolate a(up, false, 1e-6), b(down, false, 1e-6);
    a.Perform(); b.Perform();
    need(a.IsDone() && b.IsDone(), "the side of a tooth could not be drawn");
    wire.Add(BRepBuilderAPI_MakeEdge(a.Curve()).Edge());
    wire.Add(BRepBuilderAPI_MakeEdge(GC_MakeArcOfCircle(at(tip, c - half.back()), at(tip, c), at(tip, c + half.back())).Value()).Edge());
    wire.Add(BRepBuilderAPI_MakeEdge(b.Curve()).Edge());
    wire.Add(BRepBuilderAPI_MakeEdge(GC_MakeArcOfCircle(at(root, c + half.front()), at(root, c + M_PI / n), at(root, next - half.front())).Value()).Edge());
    need(wire.IsDone(), "the outline of the teeth is not closed");
  }
  TopoDS_Shape s;
  if (std::abs(twist) * (z1 - z0) * tip < 0.05) s = BRepPrimAPI_MakePrism(BRepBuilderAPI_MakeFace(wire.Wire()).Face(), gp_Vec(0, 0, z1 - z0)).Shape();
  else {
    const gp_Ax3 ax(gp_Pnt(0, 0, z0), gp::DZ());
    const double len = std::hypot(twist, 1.0);
    TopoDS_Edge helix = BRepBuilderAPI_MakeEdge(new Geom2d_Line(gp_Pnt2d(0, 0), gp_Dir2d(twist, 1)), new Geom_CylindricalSurface(ax, 1), 0, (z1 - z0) * len).Edge();
    BRepLib::BuildCurves3d(helix);
    BRepOffsetAPI_MakePipeShell pipe(BRepBuilderAPI_MakeWire(BRepBuilderAPI_MakeEdge(gp_Pnt(0, 0, z0), gp_Pnt(0, 0, z1)).Edge()).Wire());
    pipe.SetMode(BRepBuilderAPI_MakeWire(helix).Wire(), true);
    pipe.Add(wire.Wire());
    pipe.Build();
    need(pipe.IsDone() && pipe.MakeSolid(), "the twisted teeth could not be built");
    s = pipe.Shape();
  }
  if (volume(s) < 0) s.Reverse();
  const double is = volume(s), should = area * (z1 - z0);
  need(std::abs(is - should) < 0.03 * should, "the teeth came out wrong");
  return s;
}

void write_view(const TopoDS_Shape& s, const char* file) {
  BRepMesh_IncrementalMesh(s, 0.02, false, 0.1, true);
  std::vector<float> pos, nor;
  std::vector<uint32_t> tri;
  for (TopExp_Explorer e(s, TopAbs_FACE); e.More(); e.Next()) {
    const TopoDS_Face face = TopoDS::Face(e.Current());
    TopLoc_Location loc;
    const Handle(Poly_Triangulation) t = BRep_Tool::Triangulation(face, loc);
    need(!t.IsNull(), "a face could not be drawn");
    BRepLib_ToolTriangulatedShape::ComputeNormals(face, t);
    const bool back = face.Orientation() == TopAbs_REVERSED;
    const uint32_t base = uint32_t(pos.size() / 3);
    for (int i = 1; i <= t->NbNodes(); i++) {
      const gp_Pnt p = t->Node(i).Transformed(loc.Transformation());
      const gp_Dir n = t->Normal(i).Transformed(loc.Transformation());
      for (int a = 1; a <= 3; a++) { pos.push_back(float(p.Coord(a))); nor.push_back(float(back ? -n.Coord(a) : n.Coord(a))); }
    }
    for (int i = 1; i <= t->NbTriangles(); i++) {
      int a, b, c;
      t->Triangle(i).Get(a, b, c);
      if (back) std::swap(b, c);
      for (const int v : {a, b, c}) tri.push_back(base + uint32_t(v - 1));
    }
  }
  const uint32_t head[2] = {uint32_t(pos.size() / 3), uint32_t(tri.size() / 3)};
  std::ofstream f(file, std::ios::binary | std::ios::trunc);
  f.write("SCCAD01\n", 8);
  f.write(reinterpret_cast<const char*>(head), 8);
  f.write(reinterpret_cast<const char*>(pos.data()), std::streamsize(pos.size() * 4));
  f.write(reinterpret_cast<const char*>(nor.data()), std::streamsize(nor.size() * 4));
  f.write(reinterpret_cast<const char*>(tri.data()), std::streamsize(tri.size() * 4));
  f.flush();
  need(bool(f), "the view could not be written");
}

void run(char** argv) {
  const Json j = Json::parse(std::ifstream(argv[1]));
  const std::vector<double> edges = j.at("edges");
  std::vector<double> tops = j.at("tops");
  const double bottom = j.at("bottom");
  need(!tops.empty() && edges.size() == tops.size() + 1, "sizes are missing");
  const bool geared = j.contains("gear") && !j["gear"].is_null();
  const double tall = tops[0];
  if (geared) tops[0] = tops.at(1);     // the teeth stand on the step around them
  TopoDS_Shape part = turned(edges, tops, bottom);
  double v = volume(part);
  if (geared) {
    const double in = 0.3;              // how far they reach into it
    const TopoDS_Shape g = teeth(j["gear"], tops[0] - in, tall);
    const double gv = volume(g);
    part = BRepAlgoAPI_Fuse(part, g).Shape();
    near_volume(volume(part), v + gv * (tall - tops[0]) / (tall - tops[0] + in), "the teeth and the body could not be joined");
    v = volume(part);
  }
  for (const Json& h : j.at("holes")) {
    const double x = h.at(0), y = h.at(1), r = h.at(2), top = *std::max_element(tops.begin(), tops.end()) + tall;
    part = BRepAlgoAPI_Cut(part, BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(x, y, bottom - 1), gp::DZ()), r, top - bottom + 2).Shape()).Shape();
    const double now = volume(part);
    need(now < v && now > 0, "a hole could not be cut");
    v = now;
  }
  ShapeUpgrade_UnifySameDomain same(part);
  same.Build();
  part = same.Shape();
  near_volume(volume(part), v, "the faces could not be joined");
  int solids = 0;
  TopoDS_Shape solid;
  for (TopExp_Explorer e(part, TopAbs_SOLID); e.More(); e.Next(), solids++) solid = e.Current();
  need(solids == 1 && BRepCheck_Analyzer(solid).IsValid(), "the result is not one sound solid");
  STEPControl_Writer w;
  need(w.Transfer(solid, STEPControl_AsIs) == IFSelect_RetDone && w.Write(argv[2]) == IFSelect_RetDone, "the STEP file could not be written");
  write_view(solid, argv[3]);
  std::cout << "volume " << v << std::endl;
}
}  // namespace

int main(int argc, char** argv) {
  if (argc != 4) { std::cerr << "usage: scanner-solid SIZES.json CAD.step CAD.bin\n"; return 2; }
  Message::DefaultMessenger()->RemovePrinters(STANDARD_TYPE(Message_PrinterOStream));
  try { run(argv); return 0; }
  catch (const Standard_Failure& e) { std::cerr << "scanner-solid: " << e.DynamicType()->Name() << ": " << e.GetMessageString() << "\n"; }
  catch (const std::exception& e) { std::cerr << "scanner-solid: " << e.what() << "\n"; }
  return 1;
}
