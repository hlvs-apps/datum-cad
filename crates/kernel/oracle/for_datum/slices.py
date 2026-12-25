"""slices.py SRC OUT INCLUDES: the functions of datum-occt about STEP files, cut out of SRC/shim.cpp, as a file of their own.
INCLUDES is the folder with the headers of OCCT: those that it does not have are left out."""
import os
import re
import sys

src = sys.argv[1]
lines = open(src + '/shim.cpp').read().split('\n')


def between(start, end):
    a = next(i for i, l in enumerate(lines) if l.startswith(start))
    b = next(i for i in range(a, len(lines)) if lines[i].startswith(end))
    return '\n'.join(lines[a:b]) + '\n'


includes = [l for l in lines if re.match(r'#include <\w+\.hxx>', l)]
have = sys.argv[3]
includes = [l for l in includes if os.path.exists(have + '/' + l[10:-1])]
out = '#include "rust_stub.h"\n' + '\n'.join(includes) + '''
#include <Message.hxx>
#include <Message_Messenger.hxx>
#include <Message_Printer.hxx>
#include <STEPConstruct_RenderingProperties.hxx>
#include <Quantity_ColorRGBA.hxx>
#include <Interface_CheckIterator.hxx>
#include <Interface_Check.hxx>
#include <functional>
#include <map>
#include <mutex>
#include <set>
#include <limits>
#include <algorithm>
#include <sstream>
#include <fstream>
#include <iostream>
#include "src/step_solids.h"
#include "src/step_file.h"
#include "src/facets.h"
#include "src/shim.h"
namespace datum_occt {
static std::string to_std(rust::Str s) { return std::string(s.data(), s.size()); }
static std::mutex& exchange_mutex() { static std::mutex m; return m; }
'''
out += between('class XcafDocument', '// The XCAF documents open')
out += between('constexpr int kXcafMaxDepth', '// HIDDEN-LINE REMOVAL')
out += between('// A reader\'s input from bytes', '// One transfer of the STEP file, then')
out += between('static std::vector<TopoDS_Shape> explode_solids', '// A resolved mate-feature candidate')
out += between('rust::Vec<rust::String> OcctCtx::inspect_step', 'rust::Vec<std::size_t> OcctCtx::solids_of')
out += between('// PIN a STEP file', '// Split only interior edges')
out = out.replace('colour, colour, Handle(StepVisual_Colour)(), 0.0)', 'colour, colour, STEPConstruct_RenderingProperties())')
# The product found by its name, for the driver.
out += '''
TopoDS_Shape product_of(const std::string& path, const std::string& want, std::string& error) {
  try {
    XcafDocument xcaf;
    STEPCAFControl_Reader reader;
    reader.SetNameMode(Standard_True);
    if (reader.ReadFile(path.c_str()) != IFSelect_RetDone) throw std::runtime_error("STEP read failed (file missing or malformed)");
    check_step_instance_tree(reader.Reader().Model());
    if (!reader.Transfer(xcaf.get())) throw std::runtime_error("STEP transfer failed");
    const TopoDS_Shape found = find_step_product(XCAFDoc_DocumentTool::ShapeTool(xcaf.get()->Main()), want);
    if (found.IsNull()) throw std::runtime_error("no product named `" + want + "` in the STEP file");
    if (!TopExp_Explorer(found, TopAbs_SOLID).More()) throw std::runtime_error("the product `" + want + "` holds no solid");
    return found;
  } catch (const std::exception& e) {
    error = e.what();
  }
  return TopoDS_Shape();
}
}  // namespace datum_occt
'''
open(sys.argv[2], 'w').write(out)
