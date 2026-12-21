#pragma once

#include <MomentumLib/Common/Checks.h>
#include <MomentumLib/Math/Types.h>

#include <algorithm>
#include <cstddef>
#include <utility>
#include <vector>

namespace Momentum {

/// Bitset-like set of model parameter indices, matching Momentum's ParameterSet concept.
class ParameterSet {
 public:
  ParameterSet() = default;
  explicit ParameterSet(size_t count, bool value = false) : bits_(count, value) {}

  static ParameterSet all(size_t count) { return ParameterSet(count, true); }
  static ParameterSet none(size_t count) { return ParameterSet(count, false); }

  size_t size() const { return bits_.size(); }
  bool empty() const { return bits_.empty(); }
  bool test(size_t index) const {
    MOMENTUM_REQUIRE(index < bits_.size(), "ParameterSet index out of range");
    return bits_[index];
  }
  bool operator[](size_t index) const { return test(index); }
  void set(size_t index, bool value = true) {
    MOMENTUM_REQUIRE(index < bits_.size(), "ParameterSet index out of range");
    bits_[index] = value;
  }
  void reset(size_t index) { set(index, false); }
  void flip() {
    for (size_t i = 0; i < bits_.size(); ++i) bits_[i] = !bits_[i];
  }
  void resize(size_t count, bool value = false) { bits_.resize(count, value); }

  size_t count() const {
    size_t n = 0;
    for (bool b : bits_) {
      if (b) ++n;
    }
    return n;
  }
  bool any() const { return count() != 0; }

  const std::vector<bool>& bits() const { return bits_; }

 private:
  std::vector<bool> bits_;
};

/// Row-compressed sparse matrix with sorted (column, value) rows.
class SparseRowMatrix {
 public:
  using Entry = std::pair<int, Scalar>;
  using Row = std::vector<Entry>;

  SparseRowMatrix() = default;
  SparseRowMatrix(int rowsIn, int colsIn) { resize(rowsIn, colsIn); }

  void resize(int rowsIn, int colsIn) {
    MOMENTUM_VALID_ARGUMENT(rowsIn >= 0 && colsIn >= 0, "negative matrix dimensions");
    rows_ = rowsIn;
    cols_ = colsIn;
    rowsData_.assign(static_cast<size_t>(rowsIn), {});
  }

  void setDimensions(int rowsIn, int colsIn) { resize(rowsIn, colsIn); }
  int rows() const { return rows_; }
  int cols() const { return cols_; }
  bool empty() const { return rowsData_.empty(); }

  void setZero() {
    for (auto& row : rowsData_) row.clear();
  }

  void set(int row, int col, Scalar value) {
    validateIndex(row, col);
    Row& entries = rowsData_[static_cast<size_t>(row)];
    auto it = std::lower_bound(entries.begin(), entries.end(), col,
                               [](const Entry& e, int c) { return e.first < c; });
    if (it != entries.end() && it->first == col) {
      if (value == 0) {
        entries.erase(it);
      } else {
        it->second = value;
      }
    } else if (value != 0) {
      entries.insert(it, Entry{col, value});
    }
  }

  void add(int row, int col, Scalar value) {
    if (value == 0) return;
    validateIndex(row, col);
    Row& entries = rowsData_[static_cast<size_t>(row)];
    auto it = std::lower_bound(entries.begin(), entries.end(), col,
                               [](const Entry& e, int c) { return e.first < c; });
    if (it != entries.end() && it->first == col) {
      it->second += value;
      if (it->second == 0) entries.erase(it);
    } else {
      entries.insert(it, Entry{col, value});
    }
  }

  Scalar coefficient(int row, int col) const {
    MOMENTUM_REQUIRE(row >= 0 && row < rows_ && col >= 0 && col < cols_,
                     "sparse matrix index out of range");
    const Row& entries = rowsData_[static_cast<size_t>(row)];
    auto it = std::lower_bound(entries.begin(), entries.end(), col,
                               [](const Entry& e, int c) { return e.first < c; });
    if (it != entries.end() && it->first == col) return it->second;
    return 0;
  }

  const Row& row(int row) const {
    MOMENTUM_REQUIRE(row >= 0 && row < rows_, "sparse matrix row out of range");
    return rowsData_[static_cast<size_t>(row)];
  }

  void setIdentity(int n) {
    resize(n, n);
    for (int i = 0; i < n; ++i) set(i, i, Scalar(1));
  }

  /// Grows columns without discarding existing rows (append identity for new columns/rows).
  void appendIdentityColumns(int additionalCount) {
    MOMENTUM_REQUIRE(additionalCount >= 0, "negative column count");
    const int oldCols = cols_;
    const int oldRows = rows_;
    cols_ += additionalCount;
    rows_ += additionalCount;
    rowsData_.resize(static_cast<size_t>(rows_));
    for (int i = 0; i < additionalCount; ++i) {
      const int idx = oldRows + i;
      set(idx, oldCols + i, Scalar(1));
    }
  }

  std::vector<Scalar> apply(const std::vector<Scalar>& x) const {
    MOMENTUM_VALID_ARGUMENT(static_cast<int>(x.size()) == cols_,
                            "sparse matrix apply input dimension mismatch");
    std::vector<Scalar> out(static_cast<size_t>(rows_), Scalar(0));
    for (int r = 0; r < rows_; ++r) {
      Scalar sum = 0;
      for (const Entry& e : rowsData_[static_cast<size_t>(r)]) {
        sum += e.second * x[static_cast<size_t>(e.first)];
      }
      out[static_cast<size_t>(r)] = sum;
    }
    return out;
  }

  std::vector<Scalar> apply(const std::vector<Scalar>& x,
                             const std::vector<Scalar>& offsets) const {
    std::vector<Scalar> out = apply(x);
    MOMENTUM_VALID_ARGUMENT(static_cast<int>(offsets.size()) == rows_,
                            "sparse matrix offset dimension mismatch");
    for (int r = 0; r < rows_; ++r) out[static_cast<size_t>(r)] += offsets[static_cast<size_t>(r)];
    return out;
  }

  std::vector<Scalar> multiplyTranspose(const std::vector<Scalar>& y) const {
    MOMENTUM_VALID_ARGUMENT(static_cast<int>(y.size()) == rows_,
                            "sparse matrix transpose-apply input dimension mismatch");
    std::vector<Scalar> out(static_cast<size_t>(cols_), Scalar(0));
    for (int r = 0; r < rows_; ++r) {
      const Scalar yr = y[static_cast<size_t>(r)];
      if (yr == 0) continue;
      for (const Entry& e : rowsData_[static_cast<size_t>(r)]) {
        out[static_cast<size_t>(e.first)] += e.second * yr;
      }
    }
    return out;
  }

 private:
  void validateIndex(int row, int col) const {
    MOMENTUM_REQUIRE(row >= 0 && row < rows_ && col >= 0 && col < cols_,
                     "sparse matrix index out of range");
  }

  int rows_ = 0;
  int cols_ = 0;
  std::vector<Row> rowsData_;
};

}  // namespace Momentum
