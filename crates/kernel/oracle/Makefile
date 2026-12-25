# Each oracle/<name>.cpp becomes oracle/bin/<name>, linked against OCCT 8.0.2. It prints JSON goldens to stdout:
#   make -C oracle && oracle/bin/<name> > goldens/<name>.json
OCCT ?= $(HOME)/.local/opt/occt-8.0.2
CXX ?= g++
# -ffp-contract=off: no fused multiply-add, the same arithmetic Rust does, so results can match bit for bit.
CXXFLAGS ?= -O2 -std=c++17 -ffp-contract=off -fno-fast-math -I$(OCCT)/include/opencascade -Wno-deprecated-declarations -Wno-cpp
LIBS ?= -L$(OCCT)/lib -Wl,--disable-new-dtags,-rpath,$(OCCT)/lib -lTKernel -lTKMath -lTKG2d -lTKG3d -lTKGeomBase -lTKBRep -lTKGeomAlgo -lTKTopAlgo -lTKPrim -lTKBO -lTKBool -lTKShHealing -lTKMesh -lTKFillet -lTKOffset -lTKHLR -lTKXSBase -lTKDESTEP -lTKDE
# The programs about STEP files need the toolkits of the data exchange, too.
bin/step_%: LIBS += -lTKCDF -lTKLCAF -lTKCAF -lTKXCAF -lTKDE -lTKXSBase -lTKDESTEP
SRC := $(wildcard *.cpp)
BIN := $(SRC:%.cpp=bin/%)
all: $(BIN)
# heal_ops compiles one source file of OCCT once more, with maps that do not depend on addresses.
bin/heal_ops: CXXFLAGS += -I$(OCCT_SOURCE)/src/ModelingAlgorithms/TKShHealing
bin/%: %.cpp oracle.hxx
	@mkdir -p bin
	$(CXX) $(CXXFLAGS) $< -o $@ $(LIBS)
# *_bench programs time things and print no golden.
goldens: all
	@for b in $(filter-out %_bench,$(BIN)); do n=$$(basename $$b); ./$$b > ../goldens/$$n.json && echo "goldens/$$n.json"; done
.PHONY: all goldens
