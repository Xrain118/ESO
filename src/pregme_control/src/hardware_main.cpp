#include "pregme_control/hardware_profile.hpp"

// No runtime option can switch the installed node to test calibration.
int main(int argc, char ** argv)
{
#ifdef D0_SYNTHETIC_ONLY
  constexpr bool synthetic_only = true;
#else
  constexpr bool synthetic_only = false;
#endif
  return pregme_control::run_hardware_shadow(argc, argv, synthetic_only);
}
