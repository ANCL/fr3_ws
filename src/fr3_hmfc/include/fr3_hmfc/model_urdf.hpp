#pragma once
#include <fstream>
#include <iterator>
#include <stdexcept>
#include <string>

namespace fr3_hmfc {
inline std::string read_file(const std::string& path) {
  std::ifstream file(path);
  if (!file) throw std::runtime_error("Cannot open " + path);
  return {std::istreambuf_iterator<char>(file), std::istreambuf_iterator<char>()};
}
}  // namespace fr3_hmfc
