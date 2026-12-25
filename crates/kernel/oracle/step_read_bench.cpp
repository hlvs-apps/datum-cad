// step_read_bench FILE...: how long STEPControl_Reader takes to read the text and to translate all roots, with and without
// the healing.
#include <Message.hxx>
#include <Message_Messenger.hxx>
#include <STEPControl_Reader.hxx>
#include <ShapeProcess.hxx>
#include <chrono>
#include <cstdio>
#include <fstream>
#include <sstream>

int main(int argc, char** argv) {
  { STEPControl_Reader first; }
  Message::DefaultMessenger()->ChangePrinters().Clear();
  double text = 0, times[2] = {0, 0};
  for (int i = 1; i < argc; ++i) {
    std::ifstream in(argv[i]);
    std::stringstream all;
    all << in.rdbuf();
    for (const int is_raw : {0, 1}) {
      std::istringstream again(all.str());
      typedef std::chrono::steady_clock Clock;
      const Clock::time_point a = Clock::now();
      STEPControl_Reader r;
      r.ReadStream("in", again);
      if (is_raw) r.SetShapeProcessFlags(ShapeProcess::OperationsFlags());
      const Clock::time_point b = Clock::now();
      r.TransferRoots();
      const Clock::time_point c = Clock::now();
      if (!is_raw) text += std::chrono::duration<double, std::milli>(b - a).count();
      times[is_raw] += std::chrono::duration<double, std::milli>(c - b).count();
    }
  }
  std::printf("%d files: text %.1f ms, transfer %.1f ms, transfer without healing %.1f ms\n", argc - 1, text, times[0], times[1]);
}
