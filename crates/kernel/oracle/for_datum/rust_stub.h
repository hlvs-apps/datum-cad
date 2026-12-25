// What the slices of datum-occt need of cxx.
#pragma once
#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace rust {
struct Str {
  std::string s;
  Str(const std::string& t) : s(t) {}
  Str(const char* t) : s(t) {}
  const char* data() const { return s.data(); }
  std::size_t size() const { return s.size(); }
};
struct String : std::string {
  String(const std::string& t) : std::string(t) {}
  String(const char* t) : std::string(t) {}
  static String lossy(const std::string& t) { return String(t); }
};
template <class T>
struct Vec : std::vector<T> {
  using std::vector<T>::vector;
};
template <class T>
struct Slice {
  T* p;
  std::size_t n;
  Slice(T* q, std::size_t m) : p(q), n(m) {}
  T* data() const { return p; }
  std::size_t size() const { return n; }
  std::size_t length() const { return n; }
  bool empty() const { return n == 0; }
  T& operator[](std::size_t i) const { return p[i]; }
  T* begin() const { return p; }
  T* end() const { return p + n; }
};
}  // namespace rust
