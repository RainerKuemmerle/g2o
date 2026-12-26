// g2o - General Graph Optimization
// Copyright (C) 2011 R. Kuemmerle, G. Grisetti, W. Burgard
// All rights reserved.
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions are
// met:
//
// * Redistributions of source code must retain the above copyright notice,
//   this list of conditions and the following disclaimer.
// * Redistributions in binary form must reproduce the above copyright
//   notice, this list of conditions and the following disclaimer in the
//   documentation and/or other materials provided with the distribution.
//
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS
// IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED
// TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A
// PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT
// HOLDER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL,
// SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED
// TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR
// PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF
// LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING
// NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS
// SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.

#include <memory>
#include <sstream>
#include <vector>

#include "gtest/gtest.h"

#include "g2o/core/sparse_optimizer.h"
#include "g2o/types/sim3/types_seven_dof_expmap.h"

TEST(Sim3, VertexSim3ExpmapCtor) {
  auto* v = new g2o::VertexSim3Expmap();
  ASSERT_NE(nullptr, v);
  delete v;
  SUCCEED();
}

TEST(Sim3, SaveAndLoadCameraParameters) {
  const std::vector<double> values = {100, 200, 300, 400, 500,
                                      600, 700, 800, 1};
  auto v = std::make_shared<g2o::VertexSim3Expmap>();
  v->setId(0);
  ASSERT_TRUE(v->setAdditionalValues(values));
  g2o::SparseOptimizer graph;
  graph.addVertex(v);

  // save() only considers vertices which are connected by an edge
  g2o::HyperGraph::VertexSet vertices = {v};
  std::stringstream buffer;
  ASSERT_TRUE(graph.saveSubset(buffer, vertices));
  g2o::SparseOptimizer loaded;
  ASSERT_TRUE(loaded.load(buffer));
  const auto loaded_vertex =
      std::dynamic_pointer_cast<g2o::VertexSim3Expmap>(loaded.vertex(0));
  ASSERT_NE(nullptr, loaded_vertex);
  EXPECT_EQ(values, loaded_vertex->additionalValues());
  EXPECT_TRUE(loaded_vertex->_fix_scale);
}
