// What the check_fillet2d programs share: shapes as text, and cases that may end the process.
#pragma once
#include "oracle.hxx"
#include <BRepTools.hxx>
#include <Standard_Failure.hxx>
#include <TopoDS_Shape.hxx>
#include <functional>
#include <sstream>
#include <sys/wait.h>
#include <unistd.h>

static std::string text(const TopoDS_Shape &s) {
  if (s.IsNull()) return "";
  std::ostringstream o;
  BRepTools::Write(s, o, false, false, TopTools_FormatVersion_VERSION_3);
  return o.str();
}
static std::string json_text(const std::string &s) {
  std::string o = "\"";
  for (char c : s) o += c == '\n' ? std::string("\\n") : std::string(1, c);
  return o + "\"";
}
/// What `f` returns, or "" when it ends the process or takes more than 20 s.
static std::string apart(const std::function<std::string()> &f) {
  int fd[2];
  if (pipe(fd)) return "";
  std::fflush(stdout);
  pid_t child = fork();
  if (!child) {
    alarm(20);
    std::string s;
    try { s = f() + "\n"; } catch (Standard_Failure &) { _exit(3); }
    for (size_t n = 0; n < s.size();) n += write(fd[1], s.data() + n, s.size() - n);
    _exit(0);
  }
  close(fd[1]);
  std::string s;
  char b[4096];
  for (ssize_t n; (n = read(fd[0], b, sizeof b)) > 0;) s.append(b, n);
  close(fd[0]);
  int status;
  waitpid(child, &status, 0);
  if (status && !WIFEXITED(status)) std::fprintf(stderr, "a case ended with signal %d\n", WTERMSIG(status));
  return status || s.empty() ? "" : s.substr(0, s.size() - 1);
}
