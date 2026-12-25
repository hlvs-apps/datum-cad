// The arena of datum-occt, as far as the slices about STEP files use it.
#pragma once
#include <TopoDS_Shape.hxx>
#include <vector>

#include "../rust_stub.h"

namespace datum_occt {
class OcctCtx {
 public:
  std::vector<TopoDS_Shape> shapes;
  std::size_t push(const TopoDS_Shape& s) {
    shapes.push_back(s);
    return shapes.size() - 1;
  }
  const TopoDS_Shape& at(std::size_t h) const { return shapes.at(h); }
  std::size_t import_step(rust::Str path, rust::Slice<const std::uint8_t> bytes);
  rust::Vec<std::size_t> import_assembly(rust::Str path, rust::Slice<const std::uint8_t> bytes,
                                         rust::Vec<rust::String>& left_out);
  rust::Vec<rust::String> inspect_step(rust::Str path, rust::Vec<std::size_t>& out);
  void write_step(std::size_t h, rust::Str path);
  void write_step_named(std::size_t h, rust::Slice<const std::uint32_t> counts, rust::Str names, rust::Str path);
  void write_step_assembly(rust::Slice<const std::size_t> handles, rust::Str names, rust::Slice<const double> rgb,
                           rust::Str top_name, rust::Str path);
  rust::Vec<std::uint64_t> step_contents(std::size_t h) const;
};
TopoDS_Shape product_of(const std::string& path, const std::string& want, std::string& error);
}  // namespace datum_occt
