#include <reach_analysis/config.h>

namespace reach_analysis
{
Parameters parseParameters(const YAML::Node& config)
{
  const YAML::Node& opt_config = config["optimization"];
  if (!opt_config.IsDefined())
    throw std::runtime_error("Config is missing the 'optimization' block");

  Parameters params;
  params.radius = get<double>(opt_config, "radius");
  params.max_steps = get<int>(opt_config, "max_steps");
  params.step_improvement_threshold = get<double>(opt_config, "step_improvement_threshold");
  if (opt_config["max_threads"])
    params.max_threads = opt_config["max_threads"].as<std::size_t>();

  // seed_state is an optional list of { name, position } entries.
  // Joint-name validation against the IK solver is deferred to Phase 3.
  const YAML::Node seed_state_config = opt_config["seed_state"];
  if (seed_state_config)
  {
    for (auto it = seed_state_config.begin(); it != seed_state_config.end(); ++it)
    {
      const YAML::Node& entry = *it;
      params.seed_state.insert({ get<std::string>(entry, "name"), get<double>(entry, "position") });
    }
  }

  return params;
}

std::vector<std::pair<std::string, std::string>> parseTouchLinks(const YAML::Node& config)
{
  std::vector<std::pair<std::string, std::string>> pairs;
  const YAML::Node touch_links = config["touch_links"];
  if (!touch_links)
    return pairs;

  for (auto it = touch_links.begin(); it != touch_links.end(); ++it)
    pairs.emplace_back(get<std::string>(*it, "link1"), get<std::string>(*it, "link2"));

  return pairs;
}

}  // namespace reach_analysis
