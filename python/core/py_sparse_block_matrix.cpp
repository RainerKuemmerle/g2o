#include "py_sparse_block_matrix.h"

#include <map>
#include <string>
#include <vector>

#include "g2opy.h"

#include "g2o/core/sparse_block_matrix.h"

namespace g2o {

namespace {
template <class MatrixType = MatrixX>
void templatedSparseBlockMatrix(py::module_& m, const std::string& suffix) {
  using CLS = SparseBlockMatrix<MatrixType>;

  py::class_<CLS>(m, ("SparseBlockMatrix" + suffix).c_str())
      .def(py::init<>())
      .def("clear", &CLS::clear, "dealloc"_a = false)
      .def("cols", &CLS::cols)
      .def("rows", &CLS::rows)
      .def("block",
           static_cast<const MatrixType* (CLS::*)(int, int) const>(&CLS::block),
           "r"_a, "c"_a, py::rv_policy::reference_internal)
      .def(
          "has_block",
          [](const CLS& sparse_block, int r, int c) {
            auto it = sparse_block.blockCols()[c].find(r);
            return (it != sparse_block.blockCols()[c].end());
          },
          "r"_a, "c"_a)
      .def("rows_of_block", &CLS::rowsOfBlock)
      .def("cols_of_block", &CLS::colsOfBlock)
      .def("row_base_of_block", &CLS::rowBaseOfBlock)
      .def("col_base_of_block", &CLS::colBaseOfBlock)
      .def("non_zeros", &CLS::nonZeros)
      .def("non_zeros_blocks", &CLS::nonZeroBlocks)
      .def("scale", &CLS::scale)
      .def(
          "block_cols",
          [](const CLS& sparse_block) {
            // the matrix owns the blocks, provide views on them
            std::vector<std::map<int, MatrixType*>> result;
            result.reserve(sparse_block.blockCols().size());
            for (const auto& col : sparse_block.blockCols()) {
              auto& column_view = result.emplace_back();
              for (const auto& [row, block] : col)
                column_view.emplace(row, block.get());
            }
            return result;
          },
          py::rv_policy::reference_internal)
      .def("row_block_indices",
           static_cast<const std::vector<int>& (CLS::*)(void) const>(
               &CLS::rowBlockIndices))
      .def("col_block_indices",
           static_cast<const std::vector<int>& (CLS::*)(void) const>(
               &CLS::colBlockIndices))
      .def("write_octave", &CLS::writeOctave, "filename"_a,
           "upperTriangle"_a = false);
}
}  // namespace

void delcareSparseBlockMatrix(py::module_& m) {
  templatedSparseBlockMatrix<MatrixX>(m, "X");
}

}  // namespace g2o
