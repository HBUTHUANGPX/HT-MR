#pragma once
#include "umr/array.hpp"
namespace umr {
struct MatrixView {
  const double *data;
  size_t rows, cols;
  ptrdiff_t row_stride, col_stride;
  MatrixView transpose() const {
    return {data, cols, rows, col_stride, row_stride};
  }
};
MatrixView matrix_view(const Array &array);
std::vector<double> matmul(MatrixView a, MatrixView b);
// Output must not alias either input. Existing capacity is retained.
void matmul_into(MatrixView a, MatrixView b, std::vector<double> &out);
double dot(const double *a, ptrdiff_t stride_a, const double *b,
           ptrdiff_t stride_b, size_t n);
double norm3(const double *data);
double legacy_target_norm3(const double *data);
double row_norm3(const double *data);
} // namespace umr
