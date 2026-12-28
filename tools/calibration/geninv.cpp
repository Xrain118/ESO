// Host oracle for PX4's normalized unsaturated mixer. No uORB runtime.
#include "ControlAllocationPseudoInverse.hpp"
#include <iostream>
#include <iomanip>
int main() {
  ControlAllocationPseudoInverse allocator;
  matrix::Matrix<float, 6, 16> e{};
  for (int i=0; i<6; i++)
    for (int j=0; j<4; j++) if (!(std::cin >> e(i,j))) return 2;
  allocator.setNormalizeRPY(true);
  allocator.setEffectivenessMatrix(e, {}, {}, 4, true);
  for (int i=0; i<6; i++) {
    matrix::Vector<float,6> input{};
    input(i) = 1;
    allocator.setControlSetpoint(input);
    allocator.allocate();
    for (int j=0; j<4; j++)
      std::cout << std::setprecision(9) << allocator.getActuatorSetpoint()(j) << ' ';
  }
}
