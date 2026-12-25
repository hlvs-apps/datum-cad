# Each oracle/<name>.cpp becomes oracle/bin/<name>, linked against OCCT 8.0.2. It prints JSON goldens to stdout;
# make_goldens.py builds them, runs them side by side and knows which take arguments.
OCCT ?= $(HOME)/.local/opt/occt-8.0.2
CXX ?= g++
# -ffp-contract=off: no fused multiply-add, the same arithmetic Rust does, so results can match bit for bit.
CXXFLAGS ?= -O2 -std=c++17 -ffp-contract=off -fno-fast-math -I$(OCCT)/include/opencascade -Wno-deprecated-declarations -Wno-cpp
LIBS ?= -L$(OCCT)/lib -Wl,--disable-new-dtags,-rpath,$(OCCT)/lib -lTKernel -lTKMath -lTKG2d -lTKG3d -lTKGeomBase -lTKBRep -lTKGeomAlgo -lTKTopAlgo -lTKPrim -lTKBO -lTKBool -lTKShHealing -lTKMesh -lTKFillet -lTKOffset -lTKHLR -lTKXSBase -lTKDESTEP -lTKDE
# Oracles that compile a .cxx of OCCT in, to call its static functions.
OCCT_SOURCE ?= $(OCCT)/../../src/OCCT
bin/offset3d_tool bin/offset3d_toolparts bin/offset3d_offset bin/offset3d_chain bin/offset3d_splits_steps: CXXFLAGS += -I$(OCCT_SOURCE)/src/ModelingAlgorithms/TKOffset/BRepOffset
# It looks into the private members of a class of the .cxx.
bin/offset3d_splits_steps: CXXFLAGS += -fno-access-control
SRC := $(wildcard *.cpp)
BIN := $(SRC:%.cpp=bin/%)
all: $(BIN)
# These compile files of OCCT into themselves to reach their static functions. The flags are those of the library.
bin/chfi3d_walk bin/chfi3d_surf bin/chfi3d_corner_parts: CXXFLAGS += -DNo_Exception -fno-access-control -I$(OCCT_SOURCE)/src/ModelingAlgorithms/TKFillet/ChFi3d
bin/chfi3d_stripe bin/chfi3d_compute bin/chfi3d_corner bin/chfi3d_chamfer: CXXFLAGS += -fno-access-control
# heal_ops compiles one source file of OCCT once more, with maps that do not depend on addresses.
bin/heal_ops: CXXFLAGS += -I$(OCCT_SOURCE)/src/ModelingAlgorithms/TKShHealing
bin/%: %.cpp $(wildcard *.hxx)
	@mkdir -p bin
	$(CXX) $(CXXFLAGS) $< -o $@ $(LIBS)
.PHONY: all
