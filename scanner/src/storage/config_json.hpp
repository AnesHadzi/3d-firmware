#pragma once
#include <nlohmann/json.hpp>
#include "common/config.hpp"
namespace scanner {
// Config snapshot with the same keys as scanner.json (so it can be loaded back with load_config).
nlohmann::json config_to_json(const Config& c);
}
