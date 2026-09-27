#pragma once

#include <vector>

namespace mpc_controller::coupled_mpc {

// Storage for one HPIPM OCP-QP stage. Buffers are sized while the solver is
// constructed and then reused by every control update.
struct QpStageData {
  std::vector<double> A;
  std::vector<double> B;
  std::vector<double> b;
  std::vector<double> Q;
  std::vector<double> S;
  std::vector<double> R;
  std::vector<double> q;
  std::vector<double> r;
  std::vector<double> C;
  std::vector<double> D;
  std::vector<double> lower;
  std::vector<double> upper;
  std::vector<double> lower_mask;
  std::vector<double> upper_mask;
  std::vector<double> state_lower;
  std::vector<double> state_upper;
  std::vector<double> state_lower_mask;
  std::vector<double> state_upper_mask;
  std::vector<int> state_indices;
  std::vector<int> state_equalities;
};

}  // namespace mpc_controller::coupled_mpc
