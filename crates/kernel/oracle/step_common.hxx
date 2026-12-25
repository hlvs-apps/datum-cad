// Shared by the step_* programs that write: the text of a model, and text as JSON.
#pragma once
#include <STEPEdit.hxx>
#include <StepData_Protocol.hxx>
#include <StepData_StepModel.hxx>
#include <StepData_StepWriter.hxx>
#include <cstdio>
#include <sstream>
#include <string>

namespace step {
inline std::string json(const std::string &bytes) {
  std::string out = "\"";
  for (const char c : bytes) {
    if (c == '\n') {
      out += "\\n";
    } else if (static_cast<unsigned char>(c) < 32) {
      char b[8];
      std::snprintf(b, sizeof b, "\\u%04x", c);
      out += b;
    } else {
      if (c == '"' || c == '\\') out += '\\';
      out += c;
    }
  }
  return out + "\"";
}
inline std::string text(const occ::handle<StepData_StepModel> &model) {
  StepData_StepWriter writer(model);
  writer.SendModel(occ::down_cast<StepData_Protocol>(STEPEdit::Protocol()));
  std::ostringstream all;
  writer.Print(all);
  return all.str();
}
}  // namespace step
