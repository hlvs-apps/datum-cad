// Reads STEP files with OCCT and writes them again, without a look at what is in them: the reader and writer of the text
// alone, and what the classes of the entities do.
//
//   step_rewrite OUT_FOLDER FILE...   writes OUT_FOLDER/<n>.stp for each file and prints a line for each:
//                                     n, status, entities, fails of the file, seconds to read, seconds to write
//   step_rewrite --tidy OUT_FOLDER FILE...   the same, with the duplicates taken out between reading and writing
//   step_rewrite --json FILE...       prints the inputs and the results as a golden, every byte as a character
// Each file is read by a process of its own, since OCCT crashes on some that are wrong: then there is no line for it.
#include <chrono>
#include <cstdio>
#include <fstream>
#include <sstream>
#include <string>

#include <csignal>
#include <sys/wait.h>
#include <unistd.h>

#include <Interface_Check.hxx>
#include <STEPControl_Controller.hxx>
#include <STEPControl_Reader.hxx>
#include <STEPEdit.hxx>
#include <StepData_Protocol.hxx>
#include <StepData_StepModel.hxx>
#include <StepData_StepWriter.hxx>
#include <StepFile_Read.hxx>
#include <StepTidy_DuplicateCleaner.hxx>
#include <XSControl_WorkSession.hxx>
#include <Message.hxx>
#include <Message_Messenger.hxx>
#include <Standard_Failure.hxx>

// Bytes as the characters of the same numbers, so that any text can stand in JSON.
static std::string json(const std::string& bytes) {
  std::string out = "\"";
  char hex[8];
  for (const unsigned char c : bytes) {
    if (c == '"' || c == '\\') {
      out += '\\';
      out += static_cast<char>(c);
    } else if (c >= 32 && c < 127) {
      out += static_cast<char>(c);
    } else {
      std::snprintf(hex, sizeof hex, "\\u%04x", c);
      out += hex;
    }
  }
  return out + "\"";
}

static std::string contents(const char* path) {
  std::ifstream in(path, std::ios::binary);
  return {std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>()};
}

int main(int argc, char** argv) {
  const bool tidy = argc > 1 && std::string(argv[1]) == "--tidy";
  if (tidy) {
    ++argv;
    --argc;
  }
  const bool as_json = argc > 1 && std::string(argv[1]) == "--json";
  if (as_json) {
    std::printf("{\"oracle\":\"step_rewrite\",\"occt\":\"8.0.2\",\"cases\":[\nnull");
  }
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
    // Clears the model at its end.
    const Handle(XSControl_WorkSession) session = STEPControl_Reader().WS();
    if (tidy && status == 0) {
      session->SetModel(model);
      session->ComputeGraph();
      StepTidy_DuplicateCleaner(session).Perform();
      model = Handle(StepData_StepModel)::DownCast(session->Model());
    }
    const auto t1 = clock::now();
    if (as_json) {
      std::string text;
      if (status == 0) {
        StepData_StepWriter writer(model);
        writer.SendModel(protocol);
        std::ostringstream all;
        writer.Print(all);
        text = all.str();
      }
      std::printf(",\n{\"input\":%s,\"output\":%s}", json(contents(argv[i])).c_str(), status == 0 ? json(text).c_str() : "null");
      std::fflush(stdout);
      _exit(0);
    }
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
  if (as_json) {
    std::printf("\n]}\n");
  }
}
