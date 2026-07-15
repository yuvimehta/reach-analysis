#ifndef REACH_ANALYSIS_CONFIG_H
#define REACH_ANALYSIS_CONFIG_H

#include <yaml-cpp/yaml.h>
#include <cstddef>
#include <map>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

namespace reach_analysis
{
/** @brief Helper for getting a required YAML parameter, throwing with context on failure */
template <typename T>
T get(const YAML::Node& config, const std::string& key)
{
  if (!config[key].IsDefined())
  {
    std::stringstream ss;
    ss << "Failed to get '" << key << "' parameter within node at line " << config.Mark().line;
    throw std::runtime_error(ss.str());
  }

  try
  {
    return config[key].as<T>();
  }
  catch (const YAML::Exception& ex)
  {
    std::stringstream ss;
    ss << "Failed to cast '" << key << "' parameter to expected type (line " << ex.mark.line << ")";
    throw std::runtime_error(ss.str());
  }
}

/** @brief Zips ordered keys with ordered values into a map */
template <typename T>
std::map<std::string, T> zip(const std::vector<std::string>& keys, const std::vector<T>& values)
{
  std::map<std::string, T> map;
  for (std::size_t i = 0; i < keys.size(); ++i)
    map[keys[i]] = values.at(i);
  return map;
}

/** @brief Reach study parameters (optimization block of the config) */
struct Parameters
{
  int max_steps;
  float step_improvement_threshold;
  float radius;
  std::size_t max_threads = std::thread::hardware_concurrency();
  std::map<std::string, double> seed_state;
};

/** @brief Parses the `optimization` block of a reach study config into Parameters */
Parameters parseParameters(const YAML::Node& config);

/**
 * @brief Parses the optional top-level `touch_links` list of allowed-collision pairs
 * @details Each entry is a { link1, link2 } pair. A link allowed to touch the workpiece uses the
 * `<environment>` sentinel (see reach_analysis::ENVIRONMENT) as one member. Returns empty if absent.
 */
std::vector<std::pair<std::string, std::string>> parseTouchLinks(const YAML::Node& config);

}  // namespace reach_analysis

#endif  // REACH_ANALYSIS_CONFIG_H
