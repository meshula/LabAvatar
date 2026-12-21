#pragma once

#include <MomentumLib/Common/Checks.h>
#include <MomentumLib/Math/Types.h>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <vector>

namespace Momentum {

/// Small row-major dense matrix used by the solver and tests.
struct DenseMatrix {
  int rows = 0;
  int cols = 0;
  std::vector<Scalar> data;

  DenseMatrix() = default;
  DenseMatrix(int rowsIn, int colsIn, Scalar value = 0)
      : rows(rowsIn), cols(colsIn),
        data(static_cast<size_t>(rowsIn) * static_cast<size_t>(colsIn), value) {}

  static DenseMatrix zero(int rowsIn, int colsIn) { return DenseMatrix(rowsIn, colsIn, Scalar(0)); }
  static DenseMatrix identity(int n) {
    DenseMatrix out(n, n, Scalar(0));
    for (int i = 0; i < n; ++i) out(i, i) = 1;
    return out;
  }

  void resize(int rowsIn, int colsIn, Scalar value = 0) {
    MOMENTUM_VALID_ARGUMENT(rowsIn >= 0 && colsIn >= 0, "negative matrix dimensions");
    rows = rowsIn;
    cols = colsIn;
    data.assign(static_cast<size_t>(rows) * static_cast<size_t>(cols), value);
  }

  void setZero() { std::fill(data.begin(), data.end(), Scalar(0)); }

  Scalar& operator()(int row, int col) {
    MOMENTUM_REQUIRE(row >= 0 && row < rows && col >= 0 && col < cols, "matrix index out of range");
    return data[static_cast<size_t>(row) * static_cast<size_t>(cols) + static_cast<size_t>(col)];
  }
  Scalar operator()(int row, int col) const {
    MOMENTUM_REQUIRE(row >= 0 && row < rows && col >= 0 && col < cols, "matrix index out of range");
    return data[static_cast<size_t>(row) * static_cast<size_t>(cols) + static_cast<size_t>(col)];
  }

  bool allFinite() const {
    for (Scalar v : data) {
      if (!isFinite(v)) return false;
    }
    return true;
  }
};

inline std::vector<Scalar> operator*(const DenseMatrix& m, const std::vector<Scalar>& v) {
  MOMENTUM_VALID_ARGUMENT(static_cast<int>(v.size()) == m.cols,
                          "matrix-vector dimension mismatch");
  std::vector<Scalar> out(static_cast<size_t>(m.rows), Scalar(0));
  for (int r = 0; r < m.rows; ++r) {
    Scalar sum = 0;
    for (int c = 0; c < m.cols; ++c) {
      sum += m(r, c) * v[static_cast<size_t>(c)];
    }
    out[static_cast<size_t>(r)] = sum;
  }
  return out;
}

inline DenseMatrix transpose(const DenseMatrix& m) {
  DenseMatrix out(m.cols, m.rows, Scalar(0));
  for (int r = 0; r < m.rows; ++r) {
    for (int c = 0; c < m.cols; ++c) out(c, r) = m(r, c);
  }
  return out;
}

inline DenseMatrix operator*(const DenseMatrix& a, const DenseMatrix& b) {
  MOMENTUM_VALID_ARGUMENT(a.cols == b.rows, "matrix-matrix dimension mismatch");
  DenseMatrix out(a.rows, b.cols, Scalar(0));
  for (int r = 0; r < a.rows; ++r) {
    for (int k = 0; k < a.cols; ++k) {
      const Scalar av = a(r, k);
      if (av == 0) continue;
      for (int c = 0; c < b.cols; ++c) out(r, c) += av * b(k, c);
    }
  }
  return out;
}

/// Solves A x = b using Gaussian elimination with partial pivoting.
/// Returns false for singular/non-finite systems (x left untouched on failure).
inline bool solveLinearSystem(DenseMatrix A, std::vector<Scalar> b, std::vector<Scalar>& x) {
  if (A.rows != A.cols || static_cast<int>(b.size()) != A.rows) {
    return false;
  }
  const int n = A.rows;
  if (n == 0) {
    x.clear();
    return true;
  }
  if (!A.allFinite()) return false;
  for (Scalar v : b) {
    if (!isFinite(v)) return false;
  }

  for (int col = 0; col < n; ++col) {
    int pivotRow = col;
    Scalar pivotAbs = std::abs(A(col, col));
    for (int r = col + 1; r < n; ++r) {
      const Scalar candidate = std::abs(A(r, col));
      if (candidate > pivotAbs) {
        pivotAbs = candidate;
        pivotRow = r;
      }
    }
    if (pivotAbs <= Scalar(1e-15)) {
      return false;
    }
    if (pivotRow != col) {
      for (int c = col; c < n; ++c) {
        std::swap(A(col, c), A(pivotRow, c));
      }
      std::swap(b[static_cast<size_t>(col)], b[static_cast<size_t>(pivotRow)]);
    }
    const Scalar pivot = A(col, col);
    for (int r = col + 1; r < n; ++r) {
      const Scalar factor = A(r, col) / pivot;
      if (factor == 0) continue;
      A(r, col) = 0;
      for (int c = col + 1; c < n; ++c) {
        A(r, c) -= factor * A(col, c);
      }
      b[static_cast<size_t>(r)] -= factor * b[static_cast<size_t>(col)];
    }
  }

  std::vector<Scalar> result(static_cast<size_t>(n), Scalar(0));
  for (int r = n - 1; r >= 0; --r) {
    Scalar sum = b[static_cast<size_t>(r)];
    for (int c = r + 1; c < n; ++c) {
      sum -= A(r, c) * result[static_cast<size_t>(c)];
    }
    const Scalar diag = A(r, r);
    if (std::abs(diag) <= Scalar(1e-15)) return false;
    result[static_cast<size_t>(r)] = sum / diag;
  }
  for (Scalar v : result) {
    if (!isFinite(v)) return false;
  }
  x = std::move(result);
  return true;
}

}  // namespace Momentum
