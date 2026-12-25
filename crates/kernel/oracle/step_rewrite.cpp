// Reads STEP files with OCCT and writes them again, without a look at what is in them: the reader and writer of the text
// alone, and what the classes of the entities do.
//
//   step_rewrite OUT_FOLDER FILE...   writes OUT_FOLDER/<n>.stp for each file and prints a line for each:
//                                     n, status, entities, fails of the file, seconds to read, seconds to write
// Each file is read by a process of its own, since OCCT crashes on some that are wrong: then there is no line for it.
#include <chrono>
#include <cstdio>
#include <fstream>
#include <string>

#include <csignal>
#include <sys/wait.h>
#include <unistd.h>

#include <Interface_Check.hxx>
#include <STEPControl_Controller.hxx>
#include <STEPEdit.hxx>
#include <StepData_Protocol.hxx>
#include <StepData_StepModel.hxx>
#include <StepData_StepWriter.hxx>
#include <StepFile_Read.hxx>
#include <Message.hxx>
#include <Message_Messenger.hxx>
#include <Standard_Failure.hxx>

int main(int argc, char** argv) {
  STEPControl_Controller::Init();
  Message::DefaultMessenger()->RemovePrinters(STANDARD_TYPE(Standard_Transient));
  Message::DefaultMessenger()->ChangePrinters().Clear();
  const Handle(StepData_Protocol) protocol = Handle(StepData_Protocol)::DownCast(STEPEdit::Protocol());
  using clock = std::chrono::steady_clock;
  for (int i = 2; i < argc; ++i) {
    std::fflush(stdout);
    if (const pid_t child = fork(); child != 0) {
      waitpid(child, nullptr, 0);
      continue;
    }
    for (const int sig : {SIGSEGV, SIGABRT, SIGFPE, SIGBUS}) {
      std::signal(sig, [](int) { _exit(9); });
    }
    Handle(StepData_StepModel) model = new StepData_StepModel;
    model->InternalParameters.InitFromStatic();
    const auto t0 = clock::now();
    int status = 1;
    try {
      status = StepFile_Read(argv[i], nullptr, model, protocol);
    } catch (const Standard_Failure&) {
      status = 2;
    }
    const auto t1 = clock::now();
    const std::string out = std::string(argv[1]) + "/" + std::to_string(i - 2) + ".stp";
    if (status == 0) {
      try {
        StepData_StepWriter writer(model);
        writer.SendModel(protocol);
        std::ofstream file(out, std::ios::binary);
        writer.Print(file);
      } catch (const Standard_Failure& e) {
        std::ofstream(out) << "RAISED " << e.what() << "\n";
      }
    }
    const auto t2 = clock::now();
    const auto seconds = [](auto a, auto b) { return std::chrono::duration<double>(b - a).count(); };
    std::printf("%d %d %d %d %.4f %.4f\n", i - 2, status, model->NbEntities(), model->GlobalCheck()->NbFails(),
                seconds(t0, t1), seconds(t1, t2));
    std::fflush(stdout);
    _exit(0);
  }
}
