#pragma once

#include <string>

#include "pregme_control/shadow_observer.hpp"

namespace pregme_control
{

// 仅节点构造时读取，配置错误或摘要不符则拒绝启动。
ShadowConfig load_shadow_profile(
  const std::string & directory, const std::string & profile, const std::string & expected_sha256);

}  // namespace pregme_control
