# Each oracle/<name>.cpp becomes oracle/bin/<name>, linked against OCCT 8.0.2. It prints JSON goldens to stdout;
# make_goldens.py builds them, runs them side by side and knows which take arguments.
OCCT ?= $(HOME)/.local/opt/occt-8.0.2
CXX ?= g++
# -ffp-contract=off: no fused multiply-add, the same arithmetic Rust does, so results can match bit for bit.
CXXFLAGS ?= -O2 -std=c++17 -ffp-contract=off -fno-fast-math -I$(OCCT)/include/opencascade -Wno-deprecated-declarations -Wno-cpp
LIBS ?= -L$(OCCT)/lib -Wl,--disable-new-dtags,-rpath,$(OCCT)/lib -lTKernel -lTKMath -lTKG2d -lTKG3d -lTKGeomBase -lTKBRep -lTKGeomAlgo -lTKTopAlgo -lTKPrim -lTKBO -lTKBool -lTKShHealing -lTKMesh -lTKFillet -lTKOffset -lTKHLR
SRC := $(wildcard *.cpp)
BIN := $(SRC:%.cpp=bin/%)
all: $(BIN)
bin/%: %.cpp oracle.hxx
	@mkdir -p bin
	$(CXX) $(CXXFLAGS) $< -o $@ $(LIBS)
.PHONY: all
