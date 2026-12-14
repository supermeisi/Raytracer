#include "SceneConfig.h"
#include "StepGeometry.h"

#include <nlohmann/json.hpp>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <functional>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>
#include <utility>
#include <unordered_map>
#include <unordered_set>

namespace {

using Json = nlohmann::json;

struct YamlLine {
  std::size_t indent;
  std::string text;
};

std::string Trim(const std::string &value) {
  const std::size_t first = value.find_first_not_of(" \t\r\n");
  if (first == std::string::npos) {
    return {};
  }
  const std::size_t last = value.find_last_not_of(" \t\r\n");
  return value.substr(first, last - first + 1);
}

std::string StripYamlComment(const std::string &line) {
  bool quoted = false;
  char quote = '\0';
  for (std::size_t i = 0; i < line.size(); ++i) {
    if ((line[i] == '"' || line[i] == '\'') &&
        (i == 0 || line[i - 1] != '\\')) {
      if (!quoted) {
        quoted = true;
        quote = line[i];
      } else if (line[i] == quote) {
        quoted = false;
      }
    } else if (!quoted && line[i] == '#' &&
               (i == 0 || std::isspace(static_cast<unsigned char>(line[i - 1])))) {
      return line.substr(0, i);
    }
  }
  return line;
}

std::vector<std::string> SplitYamlFlow(const std::string &value) {
  std::vector<std::string> parts;
  std::string part;
  int bracketDepth = 0;
  bool quoted = false;
  char quote = '\0';
  for (char character : value) {
    if ((character == '"' || character == '\'') && !quoted) {
      quoted = true;
      quote = character;
    } else if (quoted && character == quote) {
      quoted = false;
    } else if (!quoted && (character == '[' || character == '{')) {
      ++bracketDepth;
    } else if (!quoted && (character == ']' || character == '}')) {
      --bracketDepth;
    } else if (!quoted && character == ',' && bracketDepth == 0) {
      parts.push_back(Trim(part));
      part.clear();
      continue;
    }
    part.push_back(character);
  }
  if (!part.empty()) {
    parts.push_back(Trim(part));
  }
  return parts;
}

std::size_t FindYamlColon(const std::string &value) {
  int bracketDepth = 0;
  bool quoted = false;
  char quote = '\0';
  for (std::size_t i = 0; i < value.size(); ++i) {
    const char character = value[i];
    if ((character == '"' || character == '\'') && !quoted) {
      quoted = true;
      quote = character;
    } else if (quoted && character == quote) {
      quoted = false;
    } else if (!quoted && (character == '[' || character == '{')) {
      ++bracketDepth;
    } else if (!quoted && (character == ']' || character == '}')) {
      --bracketDepth;
    } else if (!quoted && bracketDepth == 0 && character == ':') {
      return i;
    }
  }
  return std::string::npos;
}

Json ParseYamlScalar(const std::string &rawValue,
                     const std::string &context) {
  const std::string value = Trim(rawValue);
  if (value.empty() || value == "null" || value == "~") {
    return nullptr;
  }
  if (value == "true" || value == "True" || value == "TRUE") {
    return true;
  }
  if (value == "false" || value == "False" || value == "FALSE") {
    return false;
  }
  if (value.size() >= 2 &&
      ((value.front() == '"' && value.back() == '"') ||
       (value.front() == '\'' && value.back() == '\''))) {
    std::string text = value.substr(1, value.size() - 2);
    if (value.front() == '"') {
      try {
        return Json::parse(value).get<std::string>();
      } catch (const Json::exception &) {
      }
    } else {
      std::size_t position = 0;
      while ((position = text.find("''", position)) != std::string::npos) {
        text.replace(position, 2, "'");
        position += 1;
      }
    }
    return text;
  }
  if (value.front() == '[') {
    try {
      return Json::parse(value);
    } catch (const Json::exception &) {
      if (value.back() != ']') {
        throw std::runtime_error("invalid YAML array in " + context);
      }
      Json array = Json::array();
      const std::string inner = value.substr(1, value.size() - 2);
      for (const std::string &part : SplitYamlFlow(inner)) {
        if (!part.empty()) {
          array.push_back(ParseYamlScalar(part, context));
        }
      }
      return array;
    }
  }
  if (value.front() == '{') {
    try {
      return Json::parse(value);
    } catch (const Json::exception &) {
      if (value.back() != '}') {
        throw std::runtime_error("invalid YAML inline mapping in " + context);
      }
      Json object = Json::object();
      const std::string inner = value.substr(1, value.size() - 2);
      for (const std::string &part : SplitYamlFlow(inner)) {
        if (part.empty()) {
          continue;
        }
        const std::size_t colon = FindYamlColon(part);
        if (colon == std::string::npos) {
          throw std::runtime_error("invalid YAML inline mapping in " + context);
        }
        const std::string key = Trim(part.substr(0, colon));
        const std::string rest = Trim(part.substr(colon + 1));
        if (rest.empty()) {
          object[key] = nullptr;
        } else {
          object[key] = ParseYamlScalar(rest, context);
        }
      }
      return object;
    }
  }
  try {
    std::size_t consumed = 0;
    const double number = std::stod(value, &consumed);
    if (consumed == value.size() && std::isfinite(number)) {
      if (value.find('.') == std::string::npos &&
          value.find('e') == std::string::npos &&
          value.find('E') == std::string::npos) {
        try {
          return Json::parse(value);
        } catch (const Json::exception &) {
        }
      }
      return number;
    }
  } catch (const std::exception &) {
  }
  return value;
}

Json ParseYamlBlock(const std::vector<YamlLine> &lines, std::size_t &index,
                    std::size_t indent, const std::string &context);

Json ParseYamlBlock(const std::vector<YamlLine> &lines, std::size_t &index,
                    std::size_t indent, const std::string &context) {
  if (index >= lines.size()) {
    return Json::object();
  }

  const bool sequence = lines[index].indent == indent &&
                        lines[index].text.rfind("- ", 0) == 0;
  if (sequence) {
    Json array = Json::array();
    while (index < lines.size() && lines[index].indent == indent &&
           lines[index].text.rfind("- ", 0) == 0) {
      const std::string item = Trim(lines[index].text.substr(2));
      ++index;
      if (item.empty()) {
        array.push_back(ParseYamlBlock(lines, index,
                                       index < lines.size()
                                           ? lines[index].indent
                                           : indent + 1,
                                       context));
      } else {
        const std::size_t colon = FindYamlColon(item);
        if (colon != std::string::npos) {
          Json object = Json::object();
          const std::string key = Trim(item.substr(0, colon));
          const std::string rest = Trim(item.substr(colon + 1));
          if (rest.empty()) {
            if (index < lines.size() && lines[index].indent > indent) {
              std::size_t nestedIndent = lines[index].indent;
              object[key] =
                  ParseYamlBlock(lines, index, nestedIndent, context);
            } else {
              object[key] = nullptr;
            }
          } else {
            object[key] = ParseYamlScalar(rest, context);
          }
          if (index < lines.size() && lines[index].indent > indent) {
            Json continuation =
                ParseYamlBlock(lines, index, lines[index].indent, context);
            if (continuation.is_object()) {
              for (auto entry = continuation.begin();
                   entry != continuation.end(); ++entry) {
                object[entry.key()] = entry.value();
              }
            }
          }
          array.push_back(std::move(object));
        } else {
          array.push_back(ParseYamlScalar(item, context));
        }
      }
    }
    return array;
  }

  Json object = Json::object();
  while (index < lines.size() && lines[index].indent == indent &&
         lines[index].text.rfind("- ", 0) != 0) {
    const std::size_t colon = FindYamlColon(lines[index].text);
    if (colon == std::string::npos) {
      throw std::runtime_error("invalid YAML mapping in " + context);
    }
    const std::string key = Trim(lines[index].text.substr(0, colon));
    const std::string rest = Trim(lines[index].text.substr(colon + 1));
    ++index;
    if (rest.empty()) {
      if (index < lines.size() && lines[index].indent > indent) {
        object[key] =
            ParseYamlBlock(lines, index, lines[index].indent, context);
      } else {
        object[key] = nullptr;
      }
    } else {
      object[key] = ParseYamlScalar(rest, context);
    }
  }
  return object;
}

Json ParseYaml(const std::string &contents, const std::string &filePath) {
  std::vector<YamlLine> lines;
  std::istringstream input(contents);
  std::string line;
  while (std::getline(input, line)) {
    line = StripYamlComment(line);
    if (Trim(line).empty()) {
      continue;
    }
    std::size_t indent = 0;
    while (indent < line.size() &&
           (line[indent] == ' ')) {
      ++indent;
    }
    if (indent == line.size()) {
      continue;
    }
    if (indent % 2 != 0) {
      throw std::runtime_error("invalid YAML indentation in " + filePath);
    }
    std::string text = Trim(line);
    if (text == "---" || text == "...") {
      continue;
    }
    lines.push_back({indent, text});
  }
  if (lines.empty()) {
    throw std::runtime_error("scene YAML is empty in " + filePath);
  }
  std::size_t index = 0;
  return ParseYamlBlock(lines, index, lines.front().indent, filePath);
}

double ReadFiniteNumber(const Json &value, const std::string &description) {
  if (!value.is_number()) {
    throw std::runtime_error(description + " must be a number");
  }
  const double number = value.get<double>();
  if (!std::isfinite(number)) {
    throw std::runtime_error(description + " must be finite");
  }
  return number;
}

std::size_t ReadCount(const Json &value, const std::string &description) {
  if (!value.is_number_integer() ||
      (!value.is_number_unsigned() && value.get<std::int64_t>() < 0)) {
    throw std::runtime_error(description + " must be a nonnegative integer");
  }
  const auto count = value.get<std::uint64_t>();
  if (count > std::numeric_limits<std::size_t>::max()) {
    throw std::runtime_error(description + " exceeds the supported integer range");
  }
  return static_cast<std::size_t>(count);
}

std::array<double, 3> ReadVector3(const Json &value,
                                  const std::string &description) {
  if (!value.is_array() || value.size() != 3) {
    throw std::runtime_error(description + " must contain exactly 3 numbers");
  }
  return {ReadFiniteNumber(value[0], description + "[0]"),
          ReadFiniteNumber(value[1], description + "[1]"),
          ReadFiniteNumber(value[2], description + "[2]")};
}

double DistanceSquared(const std::array<double, 3> &left,
                       const std::array<double, 3> &right) {
  double distanceSquared = 0.0;
  for (std::size_t axis = 0; axis < 3; ++axis) {
    const double delta = left[axis] - right[axis];
    distanceSquared += delta * delta;
  }
  return distanceSquared;
}

double BoundingRadius(const ObjectDescription &object) {
  switch (object.shape) {
  case ObjectShape::Sphere:
    return object.radius;
  case ObjectShape::Box:
    return std::hypot(object.size[0] * 0.5, object.size[1] * 0.5,
                      object.size[2] * 0.5);
  case ObjectShape::Tube:
    return std::hypot(object.radius, object.size[2] * 0.5);
  case ObjectShape::Cone:
    return std::hypot(std::max(object.radius, object.topRadius),
                      object.size[2] * 0.5);
  case ObjectShape::Step: {
    double radiusSquared = 0.0;
    for (const MeshTriangle &triangle : object.triangles) {
      for (const auto *vertex : {&triangle.a, &triangle.b, &triangle.c}) {
        radiusSquared = std::max(
            radiusSquared, (*vertex)[0] * (*vertex)[0] +
                               (*vertex)[1] * (*vertex)[1] +
                               (*vertex)[2] * (*vertex)[2]);
      }
    }
    return std::sqrt(radiusSquared);
  }
  case ObjectShape::Null:
    return 0.0;
  }
  throw std::runtime_error("unknown optical object shape");
}

void ValidateScene(const SceneConfig &scene) {
  if (scene.sources.empty()) {
    throw std::runtime_error("sources must contain at least one source");
  }
  for (std::size_t i = 0; i < scene.sources.size(); ++i) {
    const SourceDescription &source = scene.sources[i];
    const std::string prefix = "sources[" + std::to_string(i) + "]";
    if (source.rayCount == 0) {
      throw std::runtime_error(prefix + ".ray_count must be greater than 0");
    }
    if (source.openingAngleDegrees < 0.0 || source.openingAngleDegrees > 180.0) {
      throw std::runtime_error(
          prefix + ".opening_angle_degrees must be between 0 and 180");
    }
    const double directionMagnitude =
        std::hypot(source.direction[0], source.direction[1], source.direction[2]);
    if (!std::isfinite(directionMagnitude) || directionMagnitude <= 0.0) {
      throw std::runtime_error(prefix + ".direction must not be the zero vector");
    }
  }
  if (scene.pathLength <= 0.0) {
    throw std::runtime_error("path_length must be greater than 0");
  }
  if (scene.minimumBranchIntensity < 0.0 ||
      scene.minimumBranchIntensity >= 1.0) {
    throw std::runtime_error(
        "optics.minimum_branch_intensity must be in [0, 1)");
  }
  if (scene.maxBoundaryInteractions < 1 || scene.maxBoundaryInteractions > 12) {
    throw std::runtime_error(
        "optics.max_boundary_interactions must be between 1 and 12");
  }
  if (scene.workerCount < 0 || scene.workerCount > 256) {
    throw std::runtime_error(
        "optics.worker_count must be between 0 (automatic) and 256");
  }
  if (scene.objects.empty()) {
    throw std::runtime_error("objects must contain at least one optical object");
  }

  for (std::size_t i = 0; i < scene.detectors.size(); ++i) {
    const PlaneDetectorDescription &detector = scene.detectors[i];
    const std::string prefix = "detectors[" + std::to_string(i) + "]";
    if (detector.width <= 0.0 || detector.height <= 0.0) {
      throw std::runtime_error(
          prefix + " width and height must be greater than 0");
    }
    if (detector.binsX < 1 || detector.binsX > 1000 || detector.binsY < 1 ||
        detector.binsY > 1000 ||
        static_cast<long long>(detector.binsX) * detector.binsY > 1000000) {
      throw std::runtime_error(
          prefix + " bins_x and bins_y must be 1-1000 with at most 1000000 "
          "total bins");
    }
    if (detector.color < 0 ||
        detector.color > std::numeric_limits<short>::max()) {
      throw std::runtime_error(prefix + ".color is outside the ROOT color "
                               "index range");
    }
    const double normalMagnitude =
        std::hypot(detector.normal[0], detector.normal[1], detector.normal[2]);
    const double axisMagnitude =
        std::hypot(detector.uAxis[0], detector.uAxis[1], detector.uAxis[2]);
    if (!std::isfinite(normalMagnitude) || !std::isfinite(axisMagnitude) ||
        normalMagnitude <= 0.0 || axisMagnitude <= 0.0) {
      throw std::runtime_error(
          prefix + ".normal and " + prefix + ".u_axis must be nonzero vectors");
    }
    const double axisNormalDot = (detector.uAxis[0] * detector.normal[0] +
                                  detector.uAxis[1] * detector.normal[1] +
                                  detector.uAxis[2] * detector.normal[2]) /
                                 axisMagnitude / normalMagnitude;
    if (std::abs(axisNormalDot) >= 1.0 - 1e-10) {
      throw std::runtime_error(
          prefix + ".u_axis must not be parallel to its normal");
    }
  }

  for (std::size_t i = 0; i < scene.objects.size(); ++i) {
    const ObjectDescription &object = scene.objects[i];
    const std::string prefix = "objects[" + std::to_string(i) + "]";
    if (object.shape == ObjectShape::Null) {
      continue;
    }
    if (object.shape == ObjectShape::Sphere && object.radius <= 0.0) {
      throw std::runtime_error(prefix + ".radius must be greater than 0");
    }
    if (object.shape == ObjectShape::Box &&
        (object.size[0] <= 0.0 || object.size[1] <= 0.0 ||
         object.size[2] <= 0.0)) {
      throw std::runtime_error(prefix + ".size values must be greater than 0");
    }
    if ((object.shape == ObjectShape::Tube ||
         object.shape == ObjectShape::Cone) &&
        (object.size[2] <= 0.0 || object.radius < 0.0 ||
         object.topRadius < 0.0 ||
         (object.shape == ObjectShape::Tube && object.radius <= 0.0) ||
         (object.shape == ObjectShape::Cone &&
          object.radius + object.topRadius <= 0.0))) {
      throw std::runtime_error(
          prefix + " requires a positive height and valid radii");
    }
    if (object.shape == ObjectShape::Step &&
        (object.triangles.empty() || object.meshDeflection <= 0.0)) {
      throw std::runtime_error(prefix +
                               " STEP mesh must contain triangles and have "
                               "positive deflection");
    }
    if (object.refractiveIndex <= 0.0) {
      throw std::runtime_error("objects[" + std::to_string(i) +
                               "].refractive_index must be greater than 0");
    }
    const double objectBound = BoundingRadius(object);
    for (std::size_t sourceIndex = 0; sourceIndex < scene.sources.size();
         ++sourceIndex) {
      if (DistanceSquared(scene.sources[sourceIndex].position, object.center) <=
          objectBound * objectBound) {
        throw std::runtime_error(
            "sources[" + std::to_string(sourceIndex) +
            "].position must be outside every optical object's bounding sphere");
      }
    }

    for (std::size_t j = 0; j < i; ++j) {
      const ObjectDescription &other = scene.objects[j];
      if (other.shape == ObjectShape::Null ||
          object.shape == ObjectShape::Null) {
        continue;
      }
      const double minDistance = objectBound + BoundingRadius(other);
      if (DistanceSquared(object.center, other.center) <=
          minDistance * minDistance) {
        throw std::runtime_error(
            "optical object bounding spheres must not overlap or touch "
            "(objects[" +
            std::to_string(j) + "] and objects[" + std::to_string(i) + "])");
      }
    }
  }
}

} // namespace

std::array<double, 3>
RotateVector3(const std::array<double, 3> &vector,
              const std::array<double, 3> &rotationDegrees) {
  constexpr double kPi = 3.14159265358979323846;
  const double x = rotationDegrees[0] * kPi / 180.0;
  const double y = rotationDegrees[1] * kPi / 180.0;
  const double z = rotationDegrees[2] * kPi / 180.0;
  const double cosX = std::cos(x);
  const double sinX = std::sin(x);
  const double cosY = std::cos(y);
  const double sinY = std::sin(y);
  const double cosZ = std::cos(z);
  const double sinZ = std::sin(z);

  double yValue = cosX * vector[1] - sinX * vector[2];
  double zValue = sinX * vector[1] + cosX * vector[2];
  double xValue = vector[0];

  const double rotatedX = cosY * xValue + sinY * zValue;
  zValue = -sinY * xValue + cosY * zValue;
  xValue = rotatedX;

  return {cosZ * xValue - sinZ * yValue,
          sinZ * xValue + cosZ * yValue,
          zValue};
}

std::array<double, 3>
InverseRotateVector3(const std::array<double, 3> &vector,
                     const std::array<double, 3> &rotationDegrees) {
  constexpr double kPi = 3.14159265358979323846;
  const double x = -rotationDegrees[0] * kPi / 180.0;
  const double y = -rotationDegrees[1] * kPi / 180.0;
  const double z = -rotationDegrees[2] * kPi / 180.0;
  const double cosX = std::cos(x);
  const double sinX = std::sin(x);
  const double cosY = std::cos(y);
  const double sinY = std::sin(y);
  const double cosZ = std::cos(z);
  const double sinZ = std::sin(z);

  double xValue = cosZ * vector[0] + sinZ * vector[1];
  double yValue = -sinZ * vector[0] + cosZ * vector[1];
  double zValue = vector[2];

  const double rotatedX = cosY * xValue - sinY * zValue;
  zValue = sinY * xValue + cosY * zValue;
  xValue = rotatedX;

  const double rotatedY = cosX * yValue - sinX * zValue;
  zValue = sinX * yValue + cosX * zValue;
  yValue = rotatedY;
  return {xValue, yValue, zValue};
}

SceneConfig LoadSceneConfig(const std::string &filePath) {
  std::ifstream input(filePath);
  if (!input) {
    throw std::runtime_error("cannot open scene file: " + filePath);
  }

  std::string contents((std::istreambuf_iterator<char>(input)),
                        std::istreambuf_iterator<char>());
  Json root;
  try {
    root = Json::parse(contents);
  } catch (const Json::exception &) {
    try {
      root = ParseYaml(contents, filePath);
    } catch (const std::exception &error) {
      throw std::runtime_error("invalid YAML in " + filePath + ": " +
                               error.what());
    }
  }

  if (!root.is_object()) {
    throw std::runtime_error("scene root must be a YAML object");
  }

  try {
    const Json &optics = root.at("optics");
    if (!optics.is_object()) {
      throw std::runtime_error("optics must be a YAML object");
    }
    const Json &maxBoundaryInteractions =
        optics.at("max_boundary_interactions");
    if (!maxBoundaryInteractions.is_number_integer()) {
      throw std::runtime_error(
          "optics.max_boundary_interactions must be an integer");
    }
    int workerCount = 0;
    if (optics.contains("worker_count")) {
      if (!optics.at("worker_count").is_number_integer()) {
        throw std::runtime_error("optics.worker_count must be an integer");
      }
      workerCount = optics.at("worker_count").get<int>();
    }

    SceneConfig scene{{},
                      ReadFiniteNumber(root.at("path_length"), "path_length"),
                      ReadFiniteNumber(optics.at("minimum_branch_intensity"),
                                       "optics.minimum_branch_intensity"),
                      maxBoundaryInteractions.get<int>(),
                      workerCount,
                      {},
                      {}};

    if (root.contains("source") && root.contains("sources")) {
      throw std::runtime_error("use either source or sources, not both");
    }
    const auto readSource = [&](const Json &source, const std::string &prefix) {
      if (!source.is_object()) {
        throw std::runtime_error(prefix + " must be a YAML object");
      }
      const std::size_t rayCount =
          ReadCount(source.at("ray_count"), prefix + ".ray_count");
      const std::size_t displayedRayCount =
          source.contains("displayed_ray_count")
              ? ReadCount(source.at("displayed_ray_count"),
                          prefix + ".displayed_ray_count")
              : rayCount;
      std::optional<std::array<int, 3>> rgb;
      if (source.contains("rgb")) {
        const Json &value = source.at("rgb");
        if (!value.is_array() || value.size() != 3) {
          throw std::runtime_error(prefix + ".rgb must contain 3 integers");
        }
        std::array<int, 3> components{};
        for (std::size_t i = 0; i < components.size(); ++i) {
          const std::size_t component =
              ReadCount(value.at(i),
                        prefix + ".rgb[" + std::to_string(i) + "]");
          if (component > 255) {
            throw std::runtime_error(prefix +
                                     ".rgb components must be in [0, 255]");
          }
          components[i] = static_cast<int>(component);
        }
        rgb = components;
      }
      scene.sources.push_back({
          ReadVector3(source.at("position"), prefix + ".position"),
          ReadVector3(source.at("direction"), prefix + ".direction"),
          rayCount, displayedRayCount,
          ReadFiniteNumber(source.at("opening_angle_degrees"),
                           prefix + ".opening_angle_degrees"),
          rgb});
    };
    if (root.contains("sources")) {
      const Json &sources = root.at("sources");
      if (!sources.is_array()) {
        throw std::runtime_error("sources must be a YAML array");
      }
      for (std::size_t i = 0; i < sources.size(); ++i) {
        readSource(sources.at(i), "sources[" + std::to_string(i) + "]");
      }
    } else if (root.contains("source")) {
      readSource(root.at("source"), "source");
    }

    const Json &objects = root.at("objects");
    if (!objects.is_array()) {
      throw std::runtime_error("objects must be a YAML array");
    }
    if (objects.size() > 256) {
      throw std::runtime_error("objects may contain at most 256 optical objects");
    }

    scene.objects.reserve(objects.size());
    std::unordered_set<std::string> objectNames;
    for (std::size_t i = 0; i < objects.size(); ++i) {
      const Json &object = objects[i];
      const std::string prefix = "objects[" + std::to_string(i) + "]";
      if (!object.is_object()) {
        throw std::runtime_error(prefix + " must be a YAML object");
      }
      const Json &typeValue = object.at("type");
      const std::string type =
          typeValue.is_null() ? "null" : typeValue.get<std::string>();
      ObjectShape shape;
      if (type == "sphere") {
        shape = ObjectShape::Sphere;
      } else if (type == "box") {
        shape = ObjectShape::Box;
      } else if (type == "tube") {
        shape = ObjectShape::Tube;
      } else if (type == "cone") {
        shape = ObjectShape::Cone;
      } else if (type == "step") {
        shape = ObjectShape::Step;
      } else if (type == "null") {
        shape = ObjectShape::Null;
      } else {
        throw std::runtime_error(prefix +
                                 ".type must be sphere, box, tube, cone, "
                                 "step, or null");
      }

      const std::string name =
          object.value("name", type + "_" + std::to_string(i + 1));
      if (name.empty()) {
        throw std::runtime_error(prefix + ".name must not be empty");
      }
      const unsigned char first =
          static_cast<unsigned char>(name.front());
      if (!std::isalpha(first) && name.front() != '_') {
        throw std::runtime_error(
            prefix +
            ".name must use letters, digits, and underscores (start with a "
            "letter or underscore)");
      }
      for (const char character : name) {
        const unsigned char byte =
            static_cast<unsigned char>(character);
        if (!std::isalnum(byte) && character != '_') {
          throw std::runtime_error(
              prefix +
              ".name must use letters, digits, and underscores (start with a "
              "letter or underscore)");
        }
      }
      if (!objectNames.insert(name).second) {
        throw std::runtime_error("object names must be unique: " + name);
      }

      std::string referenceName;
      if (object.contains("reference")) {
        referenceName = object.at("reference").get<std::string>();
      } else if (object.contains("reference_name")) {
        referenceName = object.at("reference_name").get<std::string>();
      }
      std::array<double, 3> shift{0.0, 0.0, 0.0};
      if (object.contains("shift")) {
        shift = ReadVector3(object.at("shift"), prefix + ".shift");
      } else if (object.contains("offset")) {
        shift = ReadVector3(object.at("offset"), prefix + ".offset");
      }
      std::array<double, 3> rotation{0.0, 0.0, 0.0};
      if (object.contains("rotation")) {
        rotation =
            ReadVector3(object.at("rotation"), prefix + ".rotation");
      } else if (object.contains("rotate")) {
        rotation = ReadVector3(object.at("rotate"), prefix + ".rotate");
      }
      std::array<double, 3> center =
          object.contains("center")
              ? ReadVector3(object.at("center"), prefix + ".center")
              : std::array<double, 3>{0.0, 0.0, 0.0};

      if (shape == ObjectShape::Null) {
        scene.objects.push_back(
            ObjectDescription{name, shape, center, rotation, shift,
                              referenceName, {0.0, 0.0, 0.0}, 0.0, 0.0,
                              0.1, 1.0, 0, {}});
        continue;
      }

      const Json &colorValue = object.at("color");
      if (!colorValue.is_number_integer()) {
        throw std::runtime_error(prefix + ".color must be an integer ROOT "
                                          "color index");
      }
      const int color = colorValue.get<int>();
      if (color < 0 || color > std::numeric_limits<short>::max()) {
        throw std::runtime_error(
            prefix + ".color is outside the ROOT color index range");
      }

      ObjectDescription description{
          name, shape, center, rotation, shift, referenceName,
          {0.0, 0.0, 0.0}, 0.0, 0.0, 0.1,
          ReadFiniteNumber(object.at("refractive_index"),
                           prefix + ".refractive_index"),
          color, {}};
      if (shape == ObjectShape::Sphere || shape == ObjectShape::Tube) {
        description.radius =
            ReadFiniteNumber(object.at("radius"), prefix + ".radius");
      }
      if (shape == ObjectShape::Sphere) {
        description.size = {2.0 * description.radius, 2.0 * description.radius,
                            2.0 * description.radius};
      } else if (shape == ObjectShape::Box) {
        description.size = ReadVector3(object.at("size"), prefix + ".size");
      } else if (shape == ObjectShape::Tube) {
        description.size[2] =
            ReadFiniteNumber(object.at("height"), prefix + ".height");
      } else if (shape == ObjectShape::Cone) {
        description.radius = ReadFiniteNumber(object.at("bottom_radius"),
                                              prefix + ".bottom_radius");
        description.topRadius = ReadFiniteNumber(
            object.at("top_radius"), prefix + ".top_radius");
        description.size[2] =
            ReadFiniteNumber(object.at("height"), prefix + ".height");
      } else {
        const std::string stepFile =
            object.at("file").get<std::string>();
        if (stepFile.empty()) {
          throw std::runtime_error(prefix + ".file must not be empty");
        }
        if (object.contains("mesh_deflection")) {
          description.meshDeflection =
              ReadFiniteNumber(object.at("mesh_deflection"),
                               prefix + ".mesh_deflection");
        }
        std::filesystem::path resolvedStepFile(stepFile);
        if (resolvedStepFile.is_relative()) {
          resolvedStepFile =
              std::filesystem::path(filePath).parent_path() / resolvedStepFile;
        }
        try {
          description.triangles = LoadStepTriangles(
              resolvedStepFile.lexically_normal().string(),
              description.meshDeflection);
        } catch (const std::exception &error) {
          throw std::runtime_error(prefix + ": " + error.what());
        }
      }
      scene.objects.push_back(std::move(description));
    }

    std::unordered_map<std::string, std::size_t> objectIndices;
    for (std::size_t i = 0; i < scene.objects.size(); ++i) {
      objectIndices[scene.objects[i].name] = i;
    }
    std::vector<int> resolved(scene.objects.size(), 0);
    std::function<void(std::size_t)> resolveObject;
    resolveObject = [&](std::size_t index) {
      if (resolved[index] == 2) {
        return;
      }
      if (resolved[index] == 1) {
        throw std::runtime_error(
            "object reference cycle detected at " + scene.objects[index].name);
      }
      resolved[index] = 1;
      ObjectDescription &object = scene.objects[index];
      if (!object.referenceName.empty()) {
        const auto reference = objectIndices.find(object.referenceName);
        if (reference == objectIndices.end()) {
          throw std::runtime_error(
              "object " + object.name + " references unknown object " +
              object.referenceName);
        }
        resolveObject(reference->second);
        const ObjectDescription &parent = scene.objects[reference->second];
        std::array<double, 3> localOffset = object.shift;
        for (std::size_t axis = 0; axis < 3; ++axis) {
          localOffset[axis] += object.center[axis];
        }
        const std::array<double, 3> worldOffset =
            RotateVector3(localOffset, parent.rotation);
        for (std::size_t axis = 0; axis < 3; ++axis) {
          object.center[axis] = parent.center[axis] + worldOffset[axis];
          object.rotation[axis] =
              parent.rotation[axis] + object.rotation[axis];
        }
      } else {
        for (std::size_t axis = 0; axis < 3; ++axis) {
          object.center[axis] += object.shift[axis];
        }
      }
      resolved[index] = 2;
    };
    for (std::size_t i = 0; i < scene.objects.size(); ++i) {
      resolveObject(i);
    }

    if (root.contains("detector") && root.contains("detectors")) {
      throw std::runtime_error("use either detector or detectors, not both");
    }
    const auto readDetector = [&](const Json &detector,
                                  const std::string &prefix) {
      if (!detector.is_object()) {
        throw std::runtime_error(prefix + " must be a YAML object");
      }
      const Json &binsX = detector.at("bins_x");
      const Json &binsY = detector.at("bins_y");
      const Json &colorValue = detector.at("color");
      if (!binsX.is_number_integer() || !binsY.is_number_integer()) {
        throw std::runtime_error(prefix + ".bins_x and " + prefix +
                                 ".bins_y must be integers");
      }
      if (!colorValue.is_number_integer()) {
        throw std::runtime_error(prefix + ".color must be an integer ROOT "
                                 "color index");
      }
      if (detector.contains("show_color") &&
          !detector.at("show_color").is_boolean()) {
        throw std::runtime_error(prefix + ".show_color must be a boolean");
      }

      scene.detectors.push_back(PlaneDetectorDescription{
          detector.value("name", std::string("Plane detector")),
          ReadVector3(detector.at("center"), prefix + ".center"),
          ReadVector3(detector.at("normal"), prefix + ".normal"),
          ReadVector3(detector.at("u_axis"), prefix + ".u_axis"),
          ReadFiniteNumber(detector.at("width"), prefix + ".width"),
          ReadFiniteNumber(detector.at("height"), prefix + ".height"),
          binsX.get<int>(),
          binsY.get<int>(),
          colorValue.get<int>(),
          detector.value("show_color", false)});
    };
    if (root.contains("detector") && !root.at("detector").is_null()) {
      readDetector(root.at("detector"), "detector");
    } else if (root.contains("detectors")) {
      const Json &detectors = root.at("detectors");
      if (!detectors.is_array()) {
        throw std::runtime_error("detectors must be a YAML array");
      }
      for (std::size_t i = 0; i < detectors.size(); ++i) {
        readDetector(detectors.at(i), "detectors[" + std::to_string(i) + "]");
      }
    }

    ValidateScene(scene);
    return scene;
  } catch (const Json::exception &error) {
    throw std::runtime_error("invalid scene in " + filePath + ": " +
                             error.what());
  }
}

std::vector<std::array<double, 3>>
GenerateRayDirections(const SourceDescription &source) {
  constexpr double kPi = 3.14159265358979323846;
  constexpr double kGoldenAngle = 2.39996322972865332;

  std::array<double, 3> forward = source.direction;
  const double magnitude = std::hypot(forward[0], forward[1], forward[2]);
  const double inverseMagnitude = 1.0 / magnitude;
  for (double &component : forward) {
    component *= inverseMagnitude;
  }

  const std::array<double, 3> reference =
      std::abs(forward[2]) < 0.999 ? std::array<double, 3>{0.0, 0.0, 1.0}
                                   : std::array<double, 3>{0.0, 1.0, 0.0};
  std::array<double, 3> right{
      reference[1] * forward[2] - reference[2] * forward[1],
      reference[2] * forward[0] - reference[0] * forward[2],
      reference[0] * forward[1] - reference[1] * forward[0]};
  const double rightMagnitude = std::sqrt(
      right[0] * right[0] + right[1] * right[1] + right[2] * right[2]);
  for (double &component : right) {
    component /= rightMagnitude;
  }
  const std::array<double, 3> up{forward[1] * right[2] - forward[2] * right[1],
                                 forward[2] * right[0] - forward[0] * right[2],
                                 forward[0] * right[1] - forward[1] * right[0]};

  const double halfAngle = 0.5 * source.openingAngleDegrees * kPi / 180.0;
  const double minimumCosine = std::cos(halfAngle);
  std::vector<std::array<double, 3>> directions;
  directions.reserve(source.rayCount);
  directions.push_back(forward);

  for (std::size_t i = 1; i < source.rayCount; ++i) {
    const double radialFraction =
        static_cast<double>(i) / static_cast<double>(source.rayCount - 1);
    const double cosine = 1.0 - radialFraction * (1.0 - minimumCosine);
    const double sine = std::sqrt(std::max(0.0, 1.0 - cosine * cosine));
    const double azimuth = (i - 1) * kGoldenAngle;
    const std::array<double, 3> direction{
        cosine * forward[0] +
            sine * (std::cos(azimuth) * right[0] + std::sin(azimuth) * up[0]),
        cosine * forward[1] +
            sine * (std::cos(azimuth) * right[1] + std::sin(azimuth) * up[1]),
        cosine * forward[2] +
            sine * (std::cos(azimuth) * right[2] + std::sin(azimuth) * up[2])};
    directions.push_back(direction);
  }

  return directions;
}
