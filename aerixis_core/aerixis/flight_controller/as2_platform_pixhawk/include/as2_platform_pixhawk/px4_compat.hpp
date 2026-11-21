// One AERIXIS build for several PX4 firmware generations (2026-11-16). C++ twin of
// as2_rescue_runtime/px4_compat.py:
//  - versioned PX4 messages: DDS topic "<name>_v<N>" for MESSAGE_VERSION N > 0 (topicName<T>()); PX4's
//    translation_node, started next to the XRCE-DDS agent, converts older/newer firmware versions;
//  - non-versioned messages: messageHash() reproduces PX4's FNV-1a hash over the fields of the installed
//    .msg file, to compare with PX4's /fmu/out/message_format_response before subscribing.
#ifndef AS2_PLATFORM_PIXHAWK__PX4_COMPAT_HPP_
#define AS2_PLATFORM_PIXHAWK__PX4_COMPAT_HPP_

#include <cstdint>
#include <stdexcept>
#include <fstream>
#include <set>
#include <sstream>
#include <string>
#include <type_traits>

#include <ament_index_cpp/get_package_share_directory.hpp>

namespace as2_platform_pixhawk
{
namespace px4_compat
{

template<typename T, typename = void>
struct HasMessageVersion : std::false_type {};
template<typename T>
struct HasMessageVersion<T, std::void_t<decltype(T::MESSAGE_VERSION)>>: std::true_type {};

template<typename T>
inline std::string topicName(const std::string & base)
{
  if constexpr (HasMessageVersion<T>::value) {
    if (T::MESSAGE_VERSION > 0) {
      return base + "_v" + std::to_string(T::MESSAGE_VERSION);
    }
  }
  return base;
}

inline uint32_t fnv1a(const std::string & text)
{
  uint32_t value = 0x811c9dc5u;
  for (unsigned char ch : text) {
    value ^= ch;
    value *= 0x1000193u;
  }
  return value;
}

inline std::string fieldsText(const std::string & folder, const std::string & type)
{
  static const std::set<std::string> builtin{"bool", "byte", "char", "int8", "uint8", "int16", "uint16",
    "int32", "uint32", "int64", "uint64", "float32", "float64", "string"};
  std::ifstream file(folder + "/" + type + ".msg");
  if (!file) {
    throw std::runtime_error("no message definition " + folder + "/" + type + ".msg");
  }
  std::string line, text;
  while (std::getline(file, line)) {
    line = line.substr(0, line.find('#'));
    if (line.find('=') != std::string::npos) {continue;}  // constant
    std::istringstream words(line);
    std::string field_type, name;
    if (!(words >> field_type >> name)) {continue;}
    const auto slash = field_type.find('/');
    if (slash != std::string::npos) {field_type = field_type.substr(slash + 1);}
    text += field_type + " " + name + "\n";
    const std::string base = field_type.substr(0, field_type.find('['));
    if (!builtin.count(base)) {text += fieldsText(folder, base);}
  }
  return text;
}

// Hash PX4 reports for a topic of this message type; package e.g. "px4_msgs", type e.g. "SensorGps".
inline uint32_t messageHash(const std::string & package, const std::string & type)
{
  return fnv1a(fieldsText(ament_index_cpp::get_package_share_directory(package) + "/msg", type));
}

}  // namespace px4_compat
}  // namespace as2_platform_pixhawk

#endif  // AS2_PLATFORM_PIXHAWK__PX4_COMPAT_HPP_
