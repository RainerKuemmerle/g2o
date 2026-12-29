#include "py_sparse_block_matrix.h"

#include <map>
#include <string>
#include <vector>

#include "g2opy.h"

#include "g2o/core/sparse_block_matrix.h"

namespace g2o {

namespace {
void checkBlockIndex(int index, size_t size, const char* name) {
  if (index >= 0 && static_cast<size_t>(index) < size) return;
  const std::string msg = std::string(name) + " block index " +
                          std::to_string(index) + " out of range [0, " +
                          std::to_string(size) + ")";
  throw py::index_error(msg.c_str());
}

template <class MatrixType = MatrixX>
void templatedSparseBlockMatrix(py::module_& m, const std::string& suffix) {
  using CLS = SparseBlockMatrix<MatrixType>;

  py::class_<CLS>(m, ("SparseBlockMatrix" + suffix).c_str())
      .def(py::init<>())
      .def("clear", &CLS::clear, "dealloc"_a = false)
      .def("cols", &CLS::cols)
      .def("rows", &CLS::rows)
      .def(
          "block",
          [](const CLS& sparse_block, int r, int c) {
            checkBlockIndex(r, sparse_block.rowBlockIndices().size(), "row");
            checkBlockIndex(c, sparse_block.blockCols().size(), "column");
            return sparse_block.block(r, c);
          },
          "r"_a, "c"_a, py::rv_policy::reference_internal,
          py::sig("def block(self, r: int, c: int) -> "
                  "numpy.typing.NDArray[numpy.float64] | None"))
      .def(
          "has_block",
          [](const CLS& sparse_block, int r, int c) {
            if (c < 0 ||
                static_cast<size_t>(c) >= sparse_block.blockCols().size())
              return false;
            const auto& col = sparse_block.blockCols()[c];
            return col.find(r) != col.end();
          },
          "r"_a, "c"_a)
      .def(
          "rows_of_block",
          [](const CLS& sparse_block, int r) {
            checkBlockIndex(r, sparse_block.rowBlockIndices().size(), "row");
            return sparse_block.rowsOfBlock(r);
          },
          "r"_a)
      .def(
          "cols_of_block",
          [](const CLS& sparse_block, int c) {
            checkBlockIndex(c, sparse_block.colBlockIndices().size(), "column");
            return sparse_block.colsOfBlock(c);
          },
          "c"_a)
      .def(
          "row_base_of_block",
          [](const CLS& sparse_block, int r) {
            checkBlockIndex(r, sparse_block.rowBlockIndices().size(), "row");
            return sparse_block.rowBaseOfBlock(r);
          },
          "r"_a)
      .def(
          "col_base_of_block",
          [](const CLS& sparse_block, int c) {
            checkBlockIndex(c, sparse_block.colBlockIndices().size(), "column");
            return sparse_block.colBaseOfBlock(c);
          },
          "c"_a)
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
