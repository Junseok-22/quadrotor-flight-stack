#pragma once
#include <fstream>
#include <string>
#include <vector>

namespace qsim {

// Minimal CSV writer: header once, then one row of doubles per call.
class CsvLogger {
 public:
  CsvLogger(const std::string& path, std::vector<std::string> columns);
  void write(const std::vector<double>& row);
  bool ok() const { return static_cast<bool>(out_); }

 private:
  std::ofstream out_;
  std::size_t n_cols_;
};

}  // namespace qsim
