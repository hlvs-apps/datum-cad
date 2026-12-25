// step_write_bench FILE...: how long STEPControl_Writer takes to translate the shapes and to write the text.
#include <Message.hxx>
#include <Message_Messenger.hxx>
#include <STEPControl_Writer.hxx>
#include <StepData_StepModel.hxx>
#include <chrono>

#include "heal_common.hxx"

int main(int argc, char **argv) {
  { STEPControl_Writer first; }
  Message::DefaultMessenger()->ChangePrinters().Clear();
  double transfer = 0, text = 0;
  size_t size = 0;
  for (int i = 1; i < argc; ++i) {
    const TopoDS_Shape s = heal::read(heal::slurp(argv[i]));
    typedef std::chrono::steady_clock Clock;
    const Clock::time_point a = Clock::now();
    STEPControl_Writer w;
    w.Transfer(s, STEPControl_AsIs);
    const Clock::time_point b = Clock::now();
    std::ostringstream o;
    w.WriteStream(o);
    const Clock::time_point c = Clock::now();
    transfer += std::chrono::duration<double, std::milli>(b - a).count();
    text += std::chrono::duration<double, std::milli>(c - b).count();
    size += o.str().size();
  }
  std::printf("%d shapes, %zu bytes: transfer %.1f ms, text %.1f ms\n", argc - 1, size, transfer, text);
}
