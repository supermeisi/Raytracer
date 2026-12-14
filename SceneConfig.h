#ifndef ROOT_RAY_TRACER_SCENE_CONFIG_H
#define ROOT_RAY_TRACER_SCENE_CONFIG_H

#include <array>
#include <cstddef>
#include <optional>
#include <string>
#include <vector>

enum class ObjectShape { Sphere, Box, Tube, Cone, Step, Null };

struct MeshTriangle {
  std::array<double, 3> a;
  std::array<double, 3> b;
  std::array<double, 3> c;
};

struct ObjectDescription {
  std::string name;
  ObjectShape shape;
  std::array<double, 3> center;
  std::array<double, 3> rotation;
  std::array<double, 3> shift;
  std::string referenceName;
  std::array<double, 3> size;
  double radius;
  double topRadius;
  double meshDeflection;
  double refractiveIndex;
  int color;
  std::vector<MeshTriangle> triangles;
};

struct PlaneDetectorDescription {
  std::string name;
  std::array<double, 3> center;
  std::array<double, 3> normal;
  std::array<double, 3> uAxis;
  double width;
  double height;
  int binsX;
  int binsY;
  int color;
  bool showColor = false;
};

struct SourceDescription {
  std::array<double, 3> position;
  std::array<double, 3> direction;
  std::size_t rayCount;
  std::size_t displayedRayCount;
  double openingAngleDegrees;
  std::optional<std::array<int, 3>> rgb;
};

struct SceneConfig {
  std::vector<SourceDescription> sources;
  double pathLength;
  double minimumBranchIntensity;
  int maxBoundaryInteractions;
  int workerCount;
  std::vector<ObjectDescription> objects;
  std::vector<PlaneDetectorDescription> detectors;
};

SceneConfig LoadSceneConfig(const std::string &filePath);
std::vector<std::array<double, 3>>
GenerateRayDirections(const SourceDescription &source);
std::array<double, 3>
RotateVector3(const std::array<double, 3> &vector,
              const std::array<double, 3> &rotationDegrees);
std::array<double, 3>
InverseRotateVector3(const std::array<double, 3> &vector,
                     const std::array<double, 3> &rotationDegrees);

#endif
