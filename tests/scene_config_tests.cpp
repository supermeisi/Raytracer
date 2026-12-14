#include "Detector.h"
#include "Fresnel.h"
#include "RayTracingEngine.h"
#include "SceneConfig.h"

#include <BRepPrimAPI_MakeBox.hxx>
#include <IFSelect_ReturnStatus.hxx>
#include <STEPControl_StepModelType.hxx>
#include <STEPControl_Writer.hxx>

#include <atomic>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>

namespace {

void Require(bool condition, const std::string &message) {
  if (!condition) {
    throw std::runtime_error(message);
  }
}

class TemporaryScene {
public:
  explicit TemporaryScene(const std::string &contents) {
    const auto now =
        std::chrono::steady_clock::now().time_since_epoch().count();
    path_ = std::filesystem::temp_directory_path() /
            ("raytracer-scene-" + std::to_string(now) + ".yaml");
    std::ofstream output(path_);
    output << contents;
    if (!output) {
      throw std::runtime_error("could not write temporary scene file");
    }
  }

  ~TemporaryScene() {
    std::error_code error;
    std::filesystem::remove(path_, error);
  }

  const std::filesystem::path &Path() const { return path_; }

private:
  std::filesystem::path path_;
};

class TemporaryStep {
public:
  TemporaryStep() {
    const auto now =
        std::chrono::steady_clock::now().time_since_epoch().count();
    path_ = std::filesystem::temp_directory_path() /
            ("raytracer-step-" + std::to_string(now) + ".step");
    STEPControl_Writer writer;
    if (writer.Transfer(BRepPrimAPI_MakeBox(2.0, 2.0, 2.0).Shape(),
                        STEPControl_AsIs) != IFSelect_RetDone ||
        writer.Write(path_.string().c_str()) != IFSelect_RetDone) {
      throw std::runtime_error("could not create temporary STEP test file");
    }
  }

  ~TemporaryStep() {
    std::error_code error;
    std::filesystem::remove(path_, error);
  }

  const std::filesystem::path &Path() const { return path_; }

private:
  std::filesystem::path path_;
};

bool FailsToLoad(const std::string &contents) {
  TemporaryScene file(contents);
  try {
    LoadSceneConfig(file.Path().string());
  } catch (const std::runtime_error &) {
    return true;
  }
  return false;
}

} // namespace

int main() {
  try {
    const FresnelSplit normalIncidence =
        ComputeFresnelSplit({0.0, 0.0, 1.0}, {0.0, 0.0, -1.0}, 1.0, 1.5);
    Require(normalIncidence.hasTransmission,
            "air-to-glass incidence should transmit");
    Require(std::abs(normalIncidence.reflectance - 0.04) < 1e-12,
            "normal-incidence Fresnel reflectance should be 4 percent");
    Require(std::abs(normalIncidence.transmittance +
                     normalIncidence.reflectance - 1.0) < 1e-12,
            "reflected and transmitted power fractions should sum to one");
    Require(std::abs(normalIncidence.reflectedDirection[2] + 1.0) < 1e-12 &&
                std::abs(normalIncidence.transmittedDirection[2] - 1.0) < 1e-12,
            "normal-incidence directions should be correct");

    const FresnelSplit obliqueIncidence =
        ComputeFresnelSplit({0.6, 0.0, 0.8}, {0.0, 0.0, -1.0}, 1.0, 1.5);
    Require(obliqueIncidence.hasTransmission &&
                std::abs(obliqueIncidence.transmittedDirection[0] - 0.4) <
                    1e-12,
            "oblique refraction should obey Snell's law");
    Require(std::abs(obliqueIncidence.reflectance - 0.0439) < 1e-4,
            "oblique reflectance should use the unpolarized Fresnel equations");

    const FresnelSplit totalInternalReflection = ComputeFresnelSplit(
        {std::sqrt(0.75), 0.0, 0.5}, {0.0, 0.0, -1.0}, 1.5, 1.0);
    Require(!totalInternalReflection.hasTransmission &&
                totalInternalReflection.reflectance == 1.0,
            "glass-to-air incidence above critical angle should fully reflect");
    Require(
        std::abs(totalInternalReflection.reflectedDirection[2] + 0.5) < 1e-12,
        "total internal reflection should reflect about the surface normal");

    const SceneConfig example =
        LoadSceneConfig(std::string(RAYTRACER_SOURCE_DIR) + "/scene.yaml");
    Require(example.objects.size() == 7,
            "example scene should load all optical objects and the null pivot");
    Require(example.objects.back().shape == ObjectShape::Step &&
                !example.objects.back().triangles.empty(),
            "example scene should import its STEP demonstration model");
    const SceneConfig buildExample =
        LoadSceneConfig(std::string(RAYTRACER_SOURCE_DIR) +
                        "/build/scene.yaml");
    Require(buildExample.objects.back().shape == ObjectShape::Step &&
                !buildExample.objects.back().triangles.empty(),
            "build scene should resolve the copied STEP model");
    Require(example.objects[1].name == "second_glass_sphere",
            "object names should be loaded");
    Require(example.objects[1].center[0] == 4.5,
            "object centers should be loaded");
    Require(example.objects[1].refractiveIndex == 1.33,
            "object refractive indices should be loaded");
    Require(example.objects[4].name == "tapered_lens_pivot" &&
                example.objects[5].referenceName == "tapered_lens_pivot",
            "object names with spaces should be preserved and resolved");
    Require(example.objects[0].shape == ObjectShape::Sphere &&
                example.objects[0].radius == 3.0,
            "sphere shape should be loaded");
    Require(example.sources.size() == 2 && example.sources[0].rayCount > 0 &&
                example.sources[1].position[0] == -5.0 &&
                example.sources[0].rgb == std::array<int, 3>{255, 0, 0} &&
                example.sources[1].rgb == std::array<int, 3>{0, 0, 255},
            "ray and display counts should be loaded");
    Require(example.sources[0].openingAngleDegrees == 60.0,
            "opening angle should be loaded");
    Require(example.minimumBranchIntensity == 0.01,
            "Fresnel branch threshold should be loaded");
    Require(example.maxBoundaryInteractions == 8,
            "boundary interaction limit should be loaded");
    Require(example.workerCount == 4,
            "example scene worker count should be loaded");
    Require(example.detectors.size() == 2 &&
                example.detectors[1].name == "Reflection detector" &&
                example.detectors[0].showColor && !example.detectors[1].showColor,
            "example scene should configure both plane detectors");
    Require(example.detectors[0].binsX == 100 && example.detectors[0].binsY == 100,
            "detector histogram dimensions should be loaded");

    TemporaryScene yamlBlockScene(R"yaml(
source:
  position: [0, 0, -5]
  direction: [0, 0, 1]
  ray_count: 1
  opening_angle_degrees: 0
path_length: 10
optics:
  minimum_branch_intensity: 0.01
  max_boundary_interactions: 8
objects:
  - type: sphere
    name: yaml_block_sphere
    center: [0, 0, 0]
    radius: 1
    refractive_index: 1.5
    color: 800
)yaml");
    const SceneConfig yamlBlock =
        LoadSceneConfig(yamlBlockScene.Path().string());
    Require(yamlBlock.objects.size() == 1 &&
                yamlBlock.objects[0].name == "yaml_block_sphere",
            "block-style YAML mappings and sequences should load");

    TemporaryScene yamlInlineListScene(R"yaml(
source:
  position: [0, 0, -5]
  direction: [0, 0, 1]
  ray_count: 1
  opening_angle_degrees: 0
path_length: 10
optics:
  minimum_branch_intensity: 0.01
  max_boundary_interactions: 8
objects: [{type: sphere, name: inline_yaml_sphere, center: [0, 0, 0], radius: 1, refractive_index: 1.5, color: 800}]
)yaml");
    const SceneConfig yamlInlineList =
        LoadSceneConfig(yamlInlineListScene.Path().string());
    Require(yamlInlineList.objects.size() == 1 &&
                yamlInlineList.objects[0].name == "inline_yaml_sphere",
            "inline YAML lists and mappings should load");

    TemporaryScene referenceScene(R"yaml(
source:
  position: [0, 0, -5]
  direction: [0, 0, 1]
  ray_count: 1
  opening_angle_degrees: 0
path_length: 10
optics:
  minimum_branch_intensity: 0.01
  max_boundary_interactions: 8
objects:
  - type: null
    name: pivot
    center: [2, 0, 0]
    rotation: [0, 0, 90]
  - type: sphere
    name: referenced_sphere
    reference: pivot
    shift: [1, 0, 0]
    radius: 0.5
    refractive_index: 1.5
    color: 800
)yaml");
    const SceneConfig referenced =
        LoadSceneConfig(referenceScene.Path().string());
    Require(referenced.objects.size() == 2 &&
                referenced.objects[0].shape == ObjectShape::Null &&
                std::abs(referenced.objects[1].center[0] - 2.0) < 1e-12 &&
                std::abs(referenced.objects[1].center[1] - 1.0) < 1e-12 &&
                std::abs(referenced.objects[1].rotation[2] - 90.0) < 1e-12,
            "null references should shift and rotate child objects");
    Require(FailsToLoad(R"yaml(
source:
  position: [0, 0, -5]
  direction: [0, 0, 1]
  ray_count: 1
  opening_angle_degrees: 0
path_length: 10
optics:
  minimum_branch_intensity: 0.01
  max_boundary_interactions: 8
objects:
  - type: sphere
    name: Glass sphere
    center: [0, 0, 0]
    radius: 1
    refractive_index: 1.5
    color: 800
)yaml"),
            "object names with spaces should be rejected");
    Require(FailsToLoad(R"yaml(
source:
  position: [0, 0, -5]
  direction: [0, 0, 1]
  ray_count: 1
  opening_angle_degrees: 0
path_length: 10
optics:
  minimum_branch_intensity: 0.01
  max_boundary_interactions: 8
objects:
  - type: sphere
    name: duplicate
    center: [-2, 0, 0]
    radius: 1
    refractive_index: 1.5
    color: 800
  - type: sphere
    name: duplicate
    center: [2, 0, 0]
    radius: 1
    refractive_index: 1.5
    color: 800
)yaml"),
            "duplicate object names should be rejected");

    PlaneDetectorHistogram detector(example.detectors[0]);
    const auto detectorHit =
        detector.Intersect({0.0, 0.0, -8.0}, {0.0, 0.0, 1.0}, 30.0);
    Require(detectorHit.has_value(),
            "ray along the detector normal should register a hit");
    Require(std::abs(detectorHit->distance - 16.0) < 1e-12 &&
                std::abs(detectorHit->u) < 1e-12 &&
                std::abs(detectorHit->v) < 1e-12,
            "detector hit should have expected distance and local coordinates");
    detector.Record(*detectorHit, 0.25);
    detector.Record(*detectorHit, 0.5);
    Require(std::abs(detector.TotalIntensity() - 0.75) < 1e-12,
            "detector should accumulate ray intensity");
    Require(std::abs(detector.Bins()[50 * 100 + 50] - 0.75) < 1e-12,
            "center hit should land in the center histogram bin");
    PlaneDetectorHistogram colorDetector(example.detectors[0]);
    Require(colorDetector.ColorPixels()[50 * 100 + 50] ==
                std::array<unsigned char, 3>{0, 0, 0},
            "an unlit detector should render black");
    colorDetector.Record(*detectorHit, 0.25, {255, 0, 0});
    colorDetector.Record(*detectorHit, 0.5, {0, 0, 255});
    const auto offsetHit =
        colorDetector.Intersect({2.0, 0.0, -8.0}, {0.0, 0.0, 1.0}, 30.0);
    Require(offsetHit.has_value(), "offset ray should hit detector");
    colorDetector.Record(*offsetHit, 0.375, {0, 255, 0});
    const auto colorPixels = colorDetector.ColorPixels();
    Require(colorPixels[50 * 100 + 50] ==
                    std::array<unsigned char, 3>{85, 0, 170} &&
                colorPixels[static_cast<std::size_t>(offsetHit->binY) * 100 +
                            offsetHit->binX] ==
                    std::array<unsigned char, 3>{0, 128, 0} &&
                std::abs(colorDetector.TotalIntensity() - 1.125) < 1e-12,
            "detector colors should mix and scale by detected intensity");
    PlaneDetectorHistogram defaultColorDetector(example.detectors[0]);
    defaultColorDetector.Record(*detectorHit, 1.0);
    Require(defaultColorDetector.ColorPixels()[50 * 100 + 50] ==
                std::array<unsigned char, 3>{255, 255, 255},
            "sources without an RGB value should contribute white light");
    Require(!detector.Intersect({0.0, 0.0, -8.0}, {1.0, 0.0, 0.0}, 30.0),
            "ray parallel to the detector plane should not hit it");
    Require(!detector.Intersect({30.0, 0.0, -8.0}, {0.0, 0.0, 1.0}, 30.0),
            "ray outside detector bounds should not hit it");
    Require(!detector.Intersect({0.0, 0.0, -8.0}, {0.0, 0.0, 1.0}, 10.0),
            "detector beyond the remaining ray length should not hit");
    const auto nonUnitDirectionHit =
        detector.Intersect({0.0, 0.0, -8.0}, {0.0, 0.0, 2.0}, 16.0);
    Require(nonUnitDirectionHit.has_value() &&
                std::abs(nonUnitDirectionHit->distance - 16.0) < 1e-12,
            "detector intersection should use physical distance");

    TemporaryScene detectorDisabledScene(R"json({
      "source":{"position":[0,0,-8],"direction":[0,0,1],"ray_count":1,
                "opening_angle_degrees":0},
      "path_length":10,
      "optics":{"minimum_branch_intensity":0.01,"max_boundary_interactions":8},
      "objects":[{"type":"sphere","center":[0,0,0],"radius":1,
                  "refractive_index":1.5,"color":800}]
    })json");
    Require(LoadSceneConfig(detectorDisabledScene.Path().string())
                .detectors.empty(),
            "scene should allow the detector to be omitted");
    TemporaryScene legacyDetectorScene(R"json({
      "source":{"position":[0,0,-8],"direction":[0,0,1],"ray_count":1,
                "opening_angle_degrees":0},
      "path_length":10,
      "optics":{"minimum_branch_intensity":0.01,"max_boundary_interactions":8},
      "detector":{"name":"legacy","center":[0,0,8],"normal":[0,0,1],
                  "u_axis":[1,0,0],"width":10,"height":10,"bins_x":10,
                  "bins_y":10,"color":2},
      "objects":[{"type":"sphere","center":[0,0,0],"radius":1,
                  "refractive_index":1.5,"color":800}]
    })json");
    const auto legacy = LoadSceneConfig(legacyDetectorScene.Path().string());
    Require(legacy.detectors.size() == 1 && legacy.detectors[0].name == "legacy",
            "legacy single-detector scenes should still load");
    Require(legacy.sources.size() == 1 &&
                legacy.sources[0].displayedRayCount == legacy.sources[0].rayCount &&
                !legacy.sources[0].rgb && !legacy.detectors[0].showColor,
            "omitting the display count should display all rays");

    TemporaryScene multipleSourcesScene(R"yaml(
sources:
  - position: [-2, 0, -1]
    direction: [0, 0, 1]
    rgb: [255, 0, 0]
    ray_count: 2
    displayed_ray_count: 0
    opening_angle_degrees: 0
  - position: [2, 0, -1]
    direction: [0.2, 0, 1]
    rgb: [0, 0, 255]
    ray_count: 3
    displayed_ray_count: 1
    opening_angle_degrees: 0
path_length: 10
optics:
  minimum_branch_intensity: 0.01
  max_boundary_interactions: 8
detectors:
  - center: [0, 0, 1]
    normal: [0, 0, 1]
    u_axis: [1, 0, 0]
    width: 10
    height: 10
    bins_x: 10
    bins_y: 10
    color: 2
    show_color: true
objects:
  - type: null
    name: pivot
    center: [0, 0, 0]
)yaml");
    const auto sourcesScene = LoadSceneConfig(multipleSourcesScene.Path().string());
    Require(sourcesScene.sources.size() == 2 &&
                sourcesScene.sources[0].displayedRayCount == 0 &&
                sourcesScene.sources[1].displayedRayCount == 1,
            "multiple sources should load individual display counts");
    PlaneDetectorHistogram combinedHistogram(sourcesScene.detectors[0]);
    for (const auto &source : sourcesScene.sources) {
      const auto sourceDirections = GenerateRayDirections(source);
      std::atomic<std::size_t> sourceProgress{0};
      const auto sourceRays =
          TraceRaysParallel(sourcesScene, source, sourceDirections, 2,
                            sourceProgress);
      Require(sourceRays.size() == source.rayCount &&
                  sourceProgress.load() == source.rayCount &&
                  sourceRays[0].segments[0].start == source.position &&
                  std::abs(sourceDirections[0][0] -
                           source.direction[0] /
                               std::hypot(source.direction[0],
                                          source.direction[1],
                                          source.direction[2])) < 1e-12,
              "each source should trace its own rays from its own position");
      for (const auto &ray : sourceRays) {
        for (const auto &hit : ray.detectorHits) {
          combinedHistogram.Record(hit.hit, hit.intensity, *source.rgb);
        }
      }
    }
    Require(combinedHistogram.TotalIntensity() == 5.0 &&
                combinedHistogram.Bins()[53] == 2.0 &&
                combinedHistogram.Bins()[57] == 3.0 &&
                combinedHistogram.ColorPixels()[53] ==
                    std::array<unsigned char, 3>{170, 0, 0} &&
                combinedHistogram.ColorPixels()[57] ==
                    std::array<unsigned char, 3>{0, 0, 255},
            "detectors should combine contributions from all sources");

    const auto sceneWithRgb = [](const std::string &rgb) {
      return R"json({"source":{"position":[0,0,-5],"direction":[0,0,1],
        "ray_count":1,"opening_angle_degrees":0,"rgb":)json" + rgb +
          R"json(},"path_length":10,
        "optics":{"minimum_branch_intensity":0.01,"max_boundary_interactions":8},
        "objects":[{"type":"null","name":"pivot","center":[0,0,0]}]})json";
    };
    Require(FailsToLoad(sceneWithRgb("[256,0,0]")) &&
                FailsToLoad(sceneWithRgb("[-1,0,0]")) &&
                FailsToLoad(sceneWithRgb("[1.5,0,0]")) &&
                FailsToLoad(sceneWithRgb("[1,2]")),
            "source RGB must contain three integers from 0 to 255");
    Require(FailsToLoad(R"json({
      "source":{"position":[0,0,-5],"direction":[0,0,1],"ray_count":1,
                "opening_angle_degrees":0},
      "path_length":10,
      "optics":{"minimum_branch_intensity":0.01,"max_boundary_interactions":8},
      "detector":{"center":[0,0,1],"normal":[0,0,1],"u_axis":[1,0,0],
                  "width":10,"height":10,"bins_x":10,"bins_y":10,"color":2,
                  "show_color":"true"},
      "objects":[{"type":"null","name":"pivot","center":[0,0,0]}]
    })json"), "detector show_color must be a boolean");

    const std::string sourceSceneSuffix = R"json(
      ,"path_length":10,
      "optics":{"minimum_branch_intensity":0.01,"max_boundary_interactions":8},
      "objects":[{"type":"sphere","center":[0,0,0],"radius":1,
                  "refractive_index":1.5,"color":800}]
    })json";
    Require(FailsToLoad(R"json({"sources":[])json" + sourceSceneSuffix),
            "an empty source array should be rejected");
    Require(FailsToLoad(R"json({"sources":{})json" + sourceSceneSuffix),
            "sources must be an array");
    Require(FailsToLoad(R"json({"source":{},"sources":[])json" + sourceSceneSuffix),
            "source and sources should not be combined");
    Require(FailsToLoad(R"json({"sources":[
      {"position":[0,0,-5],"direction":[0,0,1],"ray_count":1,"opening_angle_degrees":0},
      {"position":[0,0,-5],"direction":[0,0,0],"ray_count":1,"opening_angle_degrees":0}
    ])json" + sourceSceneSuffix),
            "an invalid second source should be rejected");
    Require(FailsToLoad(R"json({"sources":[
      {"position":[0,0,-5],"direction":[0,0,1],"ray_count":1,"opening_angle_degrees":0},
      {"position":[0,0,0],"direction":[0,0,1],"ray_count":1,"opening_angle_degrees":0}
    ])json" + sourceSceneSuffix),
            "every source must be outside optical objects");

    TemporaryScene emptyDetectorsScene(R"json({
      "source":{"position":[0,0,-8],"direction":[0,0,1],"ray_count":1,
                "opening_angle_degrees":0},
      "path_length":10,
      "optics":{"minimum_branch_intensity":0.01,"max_boundary_interactions":8},
      "detectors":[],
      "objects":[{"type":"sphere","center":[0,0,0],"radius":1,
                  "refractive_index":1.5,"color":800}]
    })json");
    Require(LoadSceneConfig(emptyDetectorsScene.Path().string()).detectors.empty(),
            "an empty detector array should disable detection");

    TemporaryScene manyRaysScene(R"yaml(
source:
  position: [0, 0, -8]
  direction: [0, 0, 1]
  ray_count: 10001
  displayed_ray_count: 0
  opening_angle_degrees: 0
path_length: 10
optics:
  minimum_branch_intensity: 0.01
  max_boundary_interactions: 8
detectors:
  - center: [0, 0, -7]
    normal: [0, 0, 1]
    u_axis: [1, 0, 0]
    width: 10
    height: 10
    bins_x: 10
    bins_y: 10
    color: 2
objects:
  - type: null
    name: pivot
    center: [0, 0, 0]
)yaml");
    const auto manyRays = LoadSceneConfig(manyRaysScene.Path().string());
    const auto manyDirections = GenerateRayDirections(manyRays.sources[0]);
    std::atomic<std::size_t> manyCompleted{0};
    const auto manyTraced =
        TraceRaysParallel(manyRays, manyRays.sources[0], manyDirections, 4,
                          manyCompleted);
    PlaneDetectorHistogram manyHistogram(manyRays.detectors[0]);
    for (const auto &ray : manyTraced) {
      for (const auto &hit : ray.detectorHits) {
        manyHistogram.Record(hit.hit, hit.intensity);
      }
    }
    Require(manyRays.sources[0].rayCount == 10001 &&
                manyRays.sources[0].displayedRayCount == 0 &&
                manyCompleted.load() == 10001 && manyTraced.size() == 10001 &&
                manyHistogram.TotalIntensity() == 10001,
            "more than 10000 rays should be traced and detected even when hidden");
    Require(SelectDisplayedRays(10, 3) ==
                std::vector<std::size_t>{0, 3, 6} &&
                SelectDisplayedRays(3, 10) ==
                    std::vector<std::size_t>{0, 1, 2} &&
                SelectDisplayedRays(10, 0).empty() &&
                SelectDisplayedRays(0, 10).empty(),
            "display selection should be evenly spread and capped at ray count");
    Require(SelectDisplayedRays(std::numeric_limits<std::size_t>::max(), 2) ==
                std::vector<std::size_t>{
                    0, std::numeric_limits<std::size_t>::max() / 2},
            "display selection should not overflow for large ray counts");
    TemporaryScene largeRayCountScene(R"json({
      "source":{"position":[0,0,-8],"direction":[0,0,1],
                "ray_count":2147483648,"displayed_ray_count":3,
                "opening_angle_degrees":0},
      "path_length":10,
      "optics":{"minimum_branch_intensity":0.01,"max_boundary_interactions":8},
      "objects":[{"type":"null","name":"pivot","center":[0,0,0]}]
    })json");
    const auto largeRayCount = LoadSceneConfig(largeRayCountScene.Path().string());
    Require(largeRayCount.sources[0].rayCount == 2147483648ULL &&
                largeRayCount.sources[0].displayedRayCount == 3,
            "ray counts should not be truncated to a signed int");
    Require(FailsToLoad(R"json({
      "source":{"position":[0,0,-8],"direction":[0,0,1],"ray_count":1,
                "displayed_ray_count":-1,"opening_angle_degrees":0},
      "path_length":10,
      "optics":{"minimum_branch_intensity":0.01,"max_boundary_interactions":8},
      "objects":[{"type":"null","name":"pivot","center":[0,0,0]}]
    })json"), "negative display counts should be rejected");
    Require(FailsToLoad(R"json({
      "source":{"position":[0,0,-8],"direction":[0,0,1],"ray_count":1,
                "displayed_ray_count":1.5,"opening_angle_degrees":0},
      "path_length":10,
      "optics":{"minimum_branch_intensity":0.01,"max_boundary_interactions":8},
      "objects":[{"type":"null","name":"pivot","center":[0,0,0]}]
    })json"), "fractional display counts should be rejected");

    TemporaryScene multipleDetectorsScene(R"yaml(
source:
  position: [0, 0, -3]
  direction: [0, 0, 1]
  ray_count: 1
  opening_angle_degrees: 0
path_length: 20
optics:
  minimum_branch_intensity: 0.01
  max_boundary_interactions: 8
detectors:
  - name: front
    center: [0, 0, 2]
    normal: [0, 0, -1]
    u_axis: [1, 0, 0]
    width: 10
    height: 10
    bins_x: 10
    bins_y: 10
    color: 2
  - name: back
    center: [0, 0, -4]
    normal: [0, 0, 1]
    u_axis: [1, 0, 0]
    width: 10
    height: 10
    bins_x: 8
    bins_y: 8
    color: 4
objects:
  - type: sphere
    center: [0, 0, 0]
    radius: 1
    refractive_index: 1.5
    color: 800
)yaml");
    SceneConfig multiple = LoadSceneConfig(multipleDetectorsScene.Path().string());
    Require(multiple.detectors.size() == 2 &&
                multiple.detectors[0].name == "front" &&
                multiple.detectors[1].binsX == 8,
            "detector array should load every detector in order");
    std::atomic<std::size_t> multiCompleted{0};
    const auto multiRays = TraceRaysParallel(
        multiple, multiple.sources[0], {{0.0, 0.0, 1.0}}, 1, multiCompleted);
    std::vector<PlaneDetectorHistogram> multiHistograms;
    for (const auto &description : multiple.detectors) {
      multiHistograms.emplace_back(description);
    }
    for (const auto &hit : multiRays[0].detectorHits) {
      multiHistograms.at(hit.detectorIndex).Record(hit.hit, hit.intensity);
    }
    Require(multiRays[0].detectorHits.size() == 3 &&
                std::abs(multiHistograms[0].TotalIntensity() - 0.9216) < 1e-10 &&
                std::abs(multiHistograms[1].TotalIntensity() - 0.076864) < 1e-10,
            "all transmitted and reflected branches should reach their detectors: " +
                std::to_string(multiRays[0].detectorHits.size()) + " hits, " +
                std::to_string(multiHistograms[0].TotalIntensity()) + " front, " +
                std::to_string(multiHistograms[1].TotalIntensity()) + " back");
    const auto parallelMultiRays = TraceRaysParallel(
        multiple, multiple.sources[0],
        {{0.0, 0.0, 1.0}, {0.0, 0.0, 1.0}}, 2, multiCompleted);
    for (const auto &ray : parallelMultiRays) {
      Require(ray.detectorHits.size() == multiRays[0].detectorHits.size(),
              "parallel tracing should retain all detector hits");
      for (std::size_t i = 0; i < ray.detectorHits.size(); ++i) {
        Require(ray.detectorHits[i].detectorIndex ==
                        multiRays[0].detectorHits[i].detectorIndex &&
                    ray.detectorHits[i].intensity ==
                        multiRays[0].detectorHits[i].intensity,
                "parallel tracing should preserve detector hit assignments");
      }
    }

    multiple.detectors[0].center = {0, 0, -1.5};
    multiple.detectors[1].center = {0, 0, -2};
    const auto nearestRays = TraceRaysParallel(
        multiple, multiple.sources[0], {{0.0, 0.0, 1.0}}, 1, multiCompleted);
    Require(nearestRays[0].detectorHits.size() == 1 &&
                nearestRays[0].detectorHits[0].detectorIndex == 1 &&
                std::abs(nearestRays[0].segments.back().end[2] + 2.0) < 1e-12,
            "nearest detector should absorb the ray regardless of array order");
    multiple.detectors[0].center = multiple.detectors[1].center;
    const auto tiedRays = TraceRaysParallel(
        multiple, multiple.sources[0], {{0.0, 0.0, 1.0}}, 1, multiCompleted);
    Require(tiedRays[0].detectorHits.size() == 1 &&
                tiedRays[0].detectorHits[0].detectorIndex == 0,
            "equal-distance detector hits should select the first detector");

    TemporaryScene additionalShapesScene(R"json({
      "source":{"position":[0,0,-20],"direction":[0,0,1],"ray_count":1,
                "opening_angle_degrees":0},
      "path_length":40,
      "optics":{"minimum_branch_intensity":0.01,"max_boundary_interactions":8},
      "objects":[
        {"type":"sphere","center":[0,0,0],"radius":1,
         "refractive_index":1.5,"color":800},
        {"type":"box","center":[10,0,0],"size":[2,4,6],
         "refractive_index":1.4,"color":600},
        {"type":"tube","center":[20,0,0],"radius":2,"height":6,
         "refractive_index":1.3,"color":400},
        {"type":"cone","center":[30,0,0],"bottom_radius":2,"top_radius":0.5,
         "height":6,"refractive_index":1.6,"color":2}
      ]
    })json");
    const SceneConfig additionalShapes =
        LoadSceneConfig(additionalShapesScene.Path().string());
    Require(additionalShapes.objects.size() == 4,
            "sphere, box, tube, and cone should load together");
    Require(additionalShapes.objects[1].shape == ObjectShape::Box &&
                additionalShapes.objects[1].size ==
                    std::array<double, 3>{2.0, 4.0, 6.0},
            "box dimensions should be loaded");
    Require(additionalShapes.objects[2].shape == ObjectShape::Tube &&
                additionalShapes.objects[2].radius == 2.0 &&
                additionalShapes.objects[2].size[2] == 6.0,
            "tube radius and height should be loaded");
    Require(additionalShapes.objects[3].shape == ObjectShape::Cone &&
                additionalShapes.objects[3].radius == 2.0 &&
                additionalShapes.objects[3].topRadius == 0.5,
            "cone bottom and top radii should be loaded");

    TemporaryStep stepFile;
    const std::string stepSceneJson =
        std::string(R"json({
      "source":{"position":[1,1,-5],"direction":[0,0,1],"ray_count":1,
                "opening_angle_degrees":0},
      "path_length":10,
      "optics":{"minimum_branch_intensity":0.01,"max_boundary_interactions":8},
      "objects":[{"type":"step","file":")json") +
        stepFile.Path().filename().string() +
        R"json(","center":[0,0,0],"mesh_deflection":0.1,
                  "refractive_index":1.5,"color":800}]
    })json";
    TemporaryScene stepSceneFile(stepSceneJson);
    const SceneConfig stepScene = LoadSceneConfig(stepSceneFile.Path().string());
    Require(stepScene.objects.size() == 1 &&
                stepScene.objects[0].shape == ObjectShape::Step &&
                !stepScene.objects[0].triangles.empty(),
            "STEP geometry should load and tessellate");
    std::atomic<std::size_t> stepProgress{0};
    const std::vector<std::array<double, 3>> stepRayDirection{{0, 0, 1}};
    const auto stepRays = TraceRaysParallel(
        stepScene, stepScene.sources[0], stepRayDirection, 1, stepProgress);
    bool stepObjectTraversed = false;
    for (const TracedRaySegment &segment : stepRays[0].segments) {
      stepObjectTraversed =
          stepObjectTraversed || segment.objectIndex == 0;
    }
    Require(stepObjectTraversed && !stepRays[0].segments.empty() &&
                std::abs(stepRays[0].segments[0].end[2]) < 1e-9,
            "ray should intersect the imported STEP box");
    Require(FailsToLoad(R"json({
      "source":{"position":[0,0,-5],"direction":[0,0,1],"ray_count":1,
                "opening_angle_degrees":0},
      "path_length":10,
      "optics":{"minimum_branch_intensity":0.01,"max_boundary_interactions":8},
      "objects":[{"type":"step","file":"missing.step","center":[0,0,0],
                  "refractive_index":1.5,"color":800}]
    })json"),
            "missing STEP files should report a load failure");

    for (const ObjectDescription &object : additionalShapes.objects) {
      if (object.shape == ObjectShape::Sphere) {
        continue;
      }
      SceneConfig shapeScene = additionalShapes;
      shapeScene.objects = {object};
      shapeScene.objects[0].center = {0.0, 0.0, 0.0};
      shapeScene.sources[0].position = {0.0, 0.0, -5.0};
      shapeScene.pathLength = 10.0;
      std::atomic<std::size_t> shapeProgress{0};
      const std::vector<std::array<double, 3>> straightRay{{0.0, 0.0, 1.0}};
      const auto shapeRays =
          TraceRaysParallel(shapeScene, shapeScene.sources[0], straightRay, 1,
                            shapeProgress);
      bool hitOpticalObject = false;
      for (const auto &segment : shapeRays.front().segments) {
        hitOpticalObject = hitOpticalObject || segment.objectIndex == 0;
      }
      Require(hitOpticalObject,
              "box, tube, and cone should participate in ray tracing");

      shapeScene.sources[0].position = {-5.0, 0.0, 0.0};
      const std::vector<std::array<double, 3>> sideRay{{1.0, 0.0, 0.0}};
      const auto sideRays =
          TraceRaysParallel(shapeScene, shapeScene.sources[0], sideRay, 1,
                            shapeProgress);
      bool hitSide = false;
      for (const auto &segment : sideRays.front().segments) {
        hitSide = hitSide || segment.objectIndex == 0;
      }
      Require(hitSide,
              "box, tube, and cone side surfaces should intersect rays");
    }

    SourceDescription directionSource = example.sources[0];
    directionSource.rayCount = 49;
    const std::vector<std::array<double, 3>> directions =
        GenerateRayDirections(directionSource);
    Require(directions.size() == directionSource.rayCount,
            "source should generate the configured number of rays");
    for (const auto &direction : directions) {
      const double magnitude =
          std::hypot(direction[0], direction[1], direction[2]);
      Require(std::abs(magnitude - 1.0) < 1e-12,
              "generated directions should be normalized");
      Require(direction[2] >=
                  std::cos(30.0 * 3.14159265358979323846 / 180.0) - 1e-12,
              "generated rays should stay inside the configured cone");
    }
    Require(std::abs(directions.front()[0]) < 1e-12 &&
                std::abs(directions.front()[1]) < 1e-12 &&
                std::abs(directions.front()[2] - 1.0) < 1e-12,
            "first generated ray should follow the configured source axis");

    SourceDescription angledSource = example.sources[0];
    angledSource.direction = {2.0, -1.0, 3.0};
    angledSource.rayCount = 25;
    angledSource.openingAngleDegrees = 40.0;
    const auto angledDirections = GenerateRayDirections(angledSource);
    const double axisMagnitude = std::hypot(2.0, -1.0, 3.0);
    Require(angledDirections.size() == 25,
            "ray count should remain exact for an angled source");
    for (const auto &direction : angledDirections) {
      const double axisDot =
          (2.0 * direction[0] - direction[1] + 3.0 * direction[2]) /
          axisMagnitude;
      Require(axisDot >=
                  std::cos(20.0 * 3.14159265358979323846 / 180.0) - 1e-12,
              "angled source rays should stay inside its cone");
    }

    SceneConfig threadedScene = example;
    threadedScene.detectors.resize(1);
    threadedScene.sources[0].rayCount = 64;
    threadedScene.sources[0].openingAngleDegrees = 30.0;
    const auto threadedDirections = GenerateRayDirections(threadedScene.sources[0]);
    std::atomic<std::size_t> serialCompleted{0};
    const auto serialRays =
        TraceRaysParallel(threadedScene, threadedScene.sources[0],
                          threadedDirections, 1, serialCompleted);
    Require(serialCompleted.load() == threadedDirections.size(),
            "serial tracing progress should reach the ray count");
    std::atomic<std::size_t> parallelCompleted{0};
    const auto parallelRays = TraceRaysParallel(
        threadedScene, threadedScene.sources[0], threadedDirections, 4,
        parallelCompleted);
    Require(parallelCompleted.load() == threadedDirections.size(),
            "parallel tracing progress should reach the ray count");
    Require(serialRays.size() == parallelRays.size(),
            "serial and parallel tracing should produce the same ray count");
    for (std::size_t ray = 0; ray < serialRays.size(); ++ray) {
      Require(serialRays[ray].segments.size() ==
                  parallelRays[ray].segments.size(),
              "serial and parallel tracing should produce the same segments");
      for (std::size_t segment = 0;
           segment < serialRays[ray].segments.size(); ++segment) {
        const auto &serial = serialRays[ray].segments[segment];
        const auto &parallel = parallelRays[ray].segments[segment];
        Require(serial.start == parallel.start && serial.end == parallel.end &&
                    serial.objectIndex == parallel.objectIndex &&
                    serial.intensity == parallel.intensity,
                "thread count should not change traced ray results");
      }
      Require(serialRays[ray].detectorHits.size() ==
                  parallelRays[ray].detectorHits.size(),
              "thread count should not change detector hit results");
      for (std::size_t i = 0; i < serialRays[ray].detectorHits.size(); ++i) {
        const auto &serial = serialRays[ray].detectorHits[i];
        const auto &parallel = parallelRays[ray].detectorHits[i];
        Require(serial.detectorIndex == parallel.detectorIndex &&
                    serial.hit.binX == parallel.hit.binX &&
                    serial.hit.binY == parallel.hit.binY &&
                    serial.intensity == parallel.intensity,
                "thread count should not change detector hit bins");
      }
    }

    PlaneDetectorHistogram serialHistogram(threadedScene.detectors[0]);
    PlaneDetectorHistogram parallelHistogram(threadedScene.detectors[0]);
    for (const TracedRay &ray : serialRays) {
      for (const auto &hit : ray.detectorHits) {
        serialHistogram.Record(hit.hit, hit.intensity);
      }
    }
    for (const TracedRay &ray : parallelRays) {
      for (const auto &hit : ray.detectorHits) {
        parallelHistogram.Record(hit.hit, hit.intensity);
      }
    }
    Require(serialHistogram.Bins() == parallelHistogram.Bins() &&
                serialHistogram.TotalIntensity() ==
                    parallelHistogram.TotalIntensity(),
            "serial and parallel detector histograms should match");

    Require(FailsToLoad("{"), "malformed JSON should be rejected");
    Require(FailsToLoad(R"json({
      "source":{"position":[0,0,-8],"direction":[0,0,1],"ray_count":1,
                "opening_angle_degrees":0},
      "path_length":10,
      "optics":{"minimum_branch_intensity":0.01,"max_boundary_interactions":8},
      "detectors":[{"center":[0,0,8],"normal":[0,0,1],"u_axis":[1,0,0],
                    "width":10,"height":10,"bins_x":10,"bins_y":10,"color":2},
                   {"center":[0,0,9],"normal":[0,0,1],"u_axis":[0,0,1],
                    "width":10,"height":10,"bins_x":10,"bins_y":10,"color":2}],
      "objects":[{"type":"sphere","center":[0,0,0],"radius":1,
                  "refractive_index":1.5,"color":800}]
    })json"), "invalid second detector should be rejected");
    Require(FailsToLoad(R"json({
      "source":{"position":[0,0,-8],"direction":[0,0,1],"ray_count":1,
                "opening_angle_degrees":0},
      "path_length":10, "detector":null, "detectors":[],
      "optics":{"minimum_branch_intensity":0.01,"max_boundary_interactions":8},
      "objects":[{"type":"sphere","center":[0,0,0],"radius":1,
                  "refractive_index":1.5,"color":800}]
    })json"), "singular and plural detector keys should not be combined");
    Require(FailsToLoad(R"json({
      "source":{"position":[0,0,-8],"direction":[0,0,1],"ray_count":1,
                "opening_angle_degrees":0},
      "path_length":10, "detectors":{},
      "optics":{"minimum_branch_intensity":0.01,"max_boundary_interactions":8},
      "objects":[{"type":"sphere","center":[0,0,0],"radius":1,
                  "refractive_index":1.5,"color":800}]
    })json"), "detectors must be an array");
    Require(FailsToLoad(R"json({
      "source":{"position":[0,0,-8],"direction":[0,0,1],"ray_count":1,
                "opening_angle_degrees":0},
      "path_length":10,
      "optics":{"minimum_branch_intensity":0.01,"max_boundary_interactions":8},
      "objects":[{"type":"box","center":[0,0,0],"size":[2,0,2],
                  "refractive_index":1.5,"color":800}]
    })json"),
            "box dimensions must be positive");
    Require(FailsToLoad(R"json({
      "source":{"position":[0,0,-8],"direction":[0,0,1],"ray_count":1,
                "opening_angle_degrees":0},
      "path_length":10,
      "optics":{"minimum_branch_intensity":0.01,"max_boundary_interactions":8,
                "worker_count":-1},
      "objects":[{"type":"sphere","center":[0,0,0],"radius":1,
                  "refractive_index":1.5,"color":800}]
    })json"),
            "negative worker count should be rejected");
    Require(FailsToLoad(R"json({
      "source":{"position":[0,0,-8],"direction":[0,0,1],"ray_count":1,
                "opening_angle_degrees":0},
      "path_length":10,
      "optics":{"minimum_branch_intensity":0.01,"max_boundary_interactions":8,
                "worker_count":257},
      "objects":[{"type":"sphere","center":[0,0,0],"radius":1,
                  "refractive_index":1.5,"color":800}]
    })json"),
            "worker counts above 256 should be rejected");
    Require(FailsToLoad(R"json({
      "source":{"position":[0,0,-8],"direction":[0,0,1],"ray_count":1,
                "opening_angle_degrees":0},
      "path_length":10,
      "optics":{"minimum_branch_intensity":0.01,"max_boundary_interactions":8},
      "objects":[{"type":"box","center":[0,0,0],"radius":1,
                  "refractive_index":1.5,"color":800}]
    })json"),
            "unsupported object types should be rejected");
    Require(FailsToLoad(R"json({
      "source":{"position":[0,0,-8],"direction":[0,0,1],"ray_count":1,
                "opening_angle_degrees":0},
      "path_length":10,
      "optics":{"minimum_branch_intensity":0.01,"max_boundary_interactions":8},
      "objects":[
        {"type":"sphere","center":[0,0,0],"radius":2,"refractive_index":1.5,"color":800},
        {"type":"sphere","center":[3,0,0],"radius":2,"refractive_index":1.5,"color":600}
      ]
    })json"),
            "overlapping spheres should be rejected");
    Require(FailsToLoad(R"json({
      "source":{"position":[0,0,-8],"direction":[0,0,1],"ray_count":1,
                "opening_angle_degrees":0},
      "path_length":10,
      "optics":{"minimum_branch_intensity":0.01,"max_boundary_interactions":8},
      "objects":[{"type":"sphere","center":[0,0,0],"radius":1,
                  "refractive_index":1.5,"color":999999}]
    })json"),
            "invalid ROOT color indices should be rejected");
    Require(FailsToLoad(R"json({
      "source":{"position":[0,0,-8],"direction":[0,0,1],"ray_count":0,
                "opening_angle_degrees":0},
      "path_length":10,
      "optics":{"minimum_branch_intensity":0.01,"max_boundary_interactions":8},
      "objects":[{"type":"sphere","center":[0,0,0],"radius":1,
                  "refractive_index":1.5,"color":800}]
    })json"),
            "zero ray count should be rejected");
    Require(FailsToLoad(R"json({
      "source":{"position":[0,0,-8],"direction":[0,0,0],"ray_count":1,
                "opening_angle_degrees":0},
      "path_length":10,
      "optics":{"minimum_branch_intensity":0.01,"max_boundary_interactions":8},
      "objects":[{"type":"sphere","center":[0,0,0],"radius":1,
                  "refractive_index":1.5,"color":800}]
    })json"),
            "zero source direction should be rejected");
    Require(FailsToLoad(R"json({
      "source":{"position":[0,0,-8],"direction":[0,0,1],"ray_count":1,
                "opening_angle_degrees":181},
      "path_length":10,
      "optics":{"minimum_branch_intensity":0.01,"max_boundary_interactions":8},
      "objects":[{"type":"sphere","center":[0,0,0],"radius":1,
                  "refractive_index":1.5,"color":800}]
    })json"),
            "opening angles above 180 degrees should be rejected");
    Require(FailsToLoad(R"json({
      "source":{"position":[0,0,-8],"direction":[0,0,1],"ray_count":1,
                "opening_angle_degrees":0},
      "path_length":10,
      "optics":{"minimum_branch_intensity":0.01,"max_boundary_interactions":8},
      "detector":{"center":[0,0,8],"normal":[0,0,1],"u_axis":[0,0,2],
                  "width":10,"height":10,"bins_x":10,"bins_y":10,"color":2},
      "objects":[{"type":"sphere","center":[0,0,0],"radius":1,
                  "refractive_index":1.5,"color":800}]
    })json"),
            "detector axis parallel to its normal should be rejected");
    Require(FailsToLoad(R"json({
      "source":{"position":[0,0,-8],"direction":[0,0,1],"ray_count":1,
                "opening_angle_degrees":0},
      "path_length":10,
      "optics":{"minimum_branch_intensity":0.01,"max_boundary_interactions":8},
      "detector":{"center":[0,0,8],"normal":[0,0,1],"u_axis":[1,0,0],
                  "width":10,"height":10,"bins_x":1001,"bins_y":10,"color":2},
      "objects":[{"type":"sphere","center":[0,0,0],"radius":1,
                  "refractive_index":1.5,"color":800}]
    })json"),
            "excessive detector bin count should be rejected");
    Require(FailsToLoad(R"json({
      "source":{"position":[0,0,-8],"direction":[0,0,1],"ray_count":1,
                "opening_angle_degrees":0},
      "path_length":10,
      "optics":{"minimum_branch_intensity":1,"max_boundary_interactions":8},
      "objects":[{"type":"sphere","center":[0,0,0],"radius":1,
                  "refractive_index":1.5,"color":800}]
    })json"),
            "branch intensity threshold at 1 should be rejected");

    std::cout << "Scene config tests passed\n";
    return 0;
  } catch (const std::exception &error) {
    std::cerr << "Scene config test failed: " << error.what() << '\n';
    return 1;
  }
}
