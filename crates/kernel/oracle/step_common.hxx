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
// Bytes as characters of the same number, for text that is no UTF-8.
inline std::string bytes(const std::string& text) {
  std::string out = "\"";
  for (const char c : text) {
    const unsigned char b = static_cast<unsigned char>(c);
    if (b < 32 || b > 126 || c == '"' || c == '\\') {
      char hex[8];
      std::snprintf(hex, sizeof hex, "\\u%04x", b);
      out += hex;
    } else {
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
