#pragma once

#include "g2opy.h"

//! state of an edge which may be implemented in Python
struct PyEdgeState {
  //! true while linearize_oplus() runs, the Jacobians are mapped during that
  bool inLinearize = false;
};

template <class EdgeBase>
class PyEdgeTrampoline : public EdgeBase, public PyEdgeState {
 public:
  NB_TRAMPOLINE(EdgeBase, 2);
  void computeError() override {
    NB_OVERRIDE_NAME("compute_error", computeError, );
  }
  void linearizeOplus() override {
    // restore the previous value, also if the override raises
    struct Guard {
      bool& flag;
      bool previous;
      ~Guard() { flag = previous; }
    } guard{inLinearize, inLinearize};
    inLinearize = true;
    NB_OVERRIDE_NAME("linearize_oplus", linearizeOplus, );
  }
};
