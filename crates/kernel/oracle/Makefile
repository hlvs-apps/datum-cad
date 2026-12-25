# Each oracle/<name>.cpp becomes oracle/bin/<name>, linked against OCCT 8.0.2. It prints JSON goldens to stdout;
# make_goldens.py builds them, runs them side by side and knows which take arguments.
OCCT ?= $(HOME)/.local/opt/occt-8.0.2
CXX ?= g++
# -ffp-contract=off: no fused multiply-add, the same arithmetic Rust does, so results can match bit for bit.
CXXFLAGS ?= -O2 -std=c++17 -ffp-contract=off -fno-fast-math -I$(OCCT)/include/opencascade -Wno-deprecated-declarations -Wno-cpp
LIBS ?= -L$(OCCT)/lib -Wl,--disable-new-dtags,-rpath,$(OCCT)/lib -lTKernel -lTKMath -lTKG2d -lTKG3d -lTKGeomBase -lTKBRep -lTKGeomAlgo -lTKTopAlgo -lTKPrim -lTKBO -lTKBool -lTKShHealing -lTKMesh -lTKFillet -lTKOffset -lTKHLR -lTKXSBase -lTKDESTEP -lTKDE
# The programs about STEP files need the toolkits of the data exchange, too.
bin/step_%: LIBS += -lTKCDF -lTKLCAF -lTKCAF -lTKXCAF -lTKDE -lTKXSBase -lTKDESTEP
# Oracles that compile a .cxx of OCCT in, to call its static functions.
OCCT_SOURCE ?= $(OCCT)/../../src/OCCT
bin/offset3d_tool bin/offset3d_toolparts bin/offset3d_offset bin/offset3d_chain bin/offset3d_splits_steps: CXXFLAGS += -I$(OCCT_SOURCE)/src/ModelingAlgorithms/TKOffset/BRepOffset
# It looks into the private members of a class of the .cxx.
bin/offset3d_splits_steps: CXXFLAGS += -fno-access-control
SRC := $(wildcard *.cpp)
BIN := $(SRC:%.cpp=bin/%)
all: $(BIN)
# heal_ops compiles one source file of OCCT once more, with maps that do not depend on addresses.
bin/heal_ops: CXXFLAGS += -I$(OCCT_SOURCE)/src/ModelingAlgorithms/TKShHealing
bin/%: %.cpp $(wildcard *.hxx)
	@mkdir -p bin
	$(CXX) $(CXXFLAGS) $< -o $@ $(LIBS)
# It takes the other programs in.
bin/check_sweeps bin/check_sweeps_solids: brepfill_pipeshell.cpp brepfill_thrusections.cpp brepfill_pipe.cpp brepfill_draft.cpp brepfill_evolved.cpp
.PHONY: all
