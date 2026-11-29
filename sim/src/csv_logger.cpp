#include "qsim/csv_logger.hpp"

#include <stdexcept>

namespace qsim {

CsvLogger::CsvLogger(const std::string& path, std::vector<std::string> columns)
    : out_(path), n_cols_(columns.size()) {
  if (!out_) throw std::runtime_error("cannot open " + path);
  out_.precision(10);
  for (std::size_t i = 0; i < columns.size(); ++i) out_ << (i ? "," : "") << columns[i];
  out_ << '\n';
}

void CsvLogger::write(const std::vector<double>& row) {
  if (row.size() != n_cols_) throw std::invalid_argument("CsvLogger: wrong column count");
  for (std::size_t i = 0; i < row.size(); ++i) out_ << (i ? "," : "") << row[i];
  out_ << '\n';
}

}  // namespace qsim
