#pragma once
#include "roboguard/guardrail_pipeline.hpp"
#include <filesystem>
#include <functional>
namespace go2sil {
using Step = std::function<roboguard::GuardrailOutput(const roboguard::GuardrailInput&, int)>;
void run(const std::filesystem::path& job, const std::filesystem::path& dest, const Step& remote = {});
}
