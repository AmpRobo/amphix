// Describe visuals from the original URDF; all joint FK remains in RSP.
#include "asr_sdm_amphix_kinematic/scene.hpp"

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <tinyxml2.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

namespace asr_sdm_amphix_kinematic
{
namespace
{

namespace fs = std::filesystem;

constexpr std::size_t kExpectedVisuals = 21;
constexpr std::size_t kExpectedActiveJoints = 14;

/// Python's str() of a small double keeps a decimal point, which AmphiX accepts
/// either way; keeping it makes the generated scene diffable against the old one.
std::string format_double(double value)
{
  char buffer[64];
  std::snprintf(buffer, sizeof(buffer), "%.9g", value);
  std::string text(buffer);
  if (text.find_first_of(".eEnN") == std::string::npos) {
    text += ".0";
  }
  return text;
}

std::vector<std::string> split_whitespace(const std::string & text)
{
  std::istringstream stream(text);
  std::vector<std::string> parts;
  for (std::string part; stream >> part; ) {
    parts.push_back(std::move(part));
  }
  return parts;
}

std::array<double, 3> parse_triple(const std::string & text, const char * what)
{
  const std::vector<std::string> parts = split_whitespace(text);
  if (parts.size() != 3) {
    throw std::runtime_error(std::string("Invalid ") + what);
  }
  std::array<double, 3> values{};
  for (std::size_t index = 0; index < 3; ++index) {
    std::size_t consumed = 0;
    values[index] = std::stod(parts[index], &consumed);
    if (consumed != parts[index].size() || !std::isfinite(values[index])) {
      throw std::runtime_error(std::string("Invalid ") + what);
    }
  }
  return values;
}

/// Return @p path unchanged when the file is not a binary STL.
bool is_binary_stl_impl(const fs::path & path, std::uint32_t * triangle_count)
{
  if (path.extension() != ".stl" && path.extension() != ".STL") {
    return false;
  }
  std::error_code error;
  const auto size = fs::file_size(path, error);
  if (error || size < 84) {
    return false;
  }
  std::ifstream source(path, std::ios::binary);
  char header[84] = {};
  if (!source.read(header, sizeof(header))) {
    return false;
  }
  std::uint32_t count = 0;
  std::memcpy(&count, header + 80, sizeof(count));
  // An ASCII STL never satisfies the binary size relation.
  if (size != 84ULL + static_cast<std::uint64_t>(count) * 50ULL) {
    return false;
  }
  if (triangle_count != nullptr) {
    *triangle_count = count;
  }
  return true;
}

std::string package_path(const std::string & filename)
{
  static const std::string prefix = "package://";
  if (filename.rfind(prefix, 0) != 0) {
    return filename;
  }
  const std::string remainder = filename.substr(prefix.size());
  const std::size_t slash = remainder.find('/');
  if (slash == std::string::npos) {
    throw std::runtime_error("Invalid mesh filename: " + filename);
  }
  const std::string package = remainder.substr(0, slash);
  const std::string relative = remainder.substr(slash + 1);
  return (fs::path(ament_index_cpp::get_package_share_directory(package)) / relative).string();
}

/// Prefer the upstream meshes/visual decimated variant when it exists.
fs::path decimated_mesh(const fs::path & path)
{
  if (path.parent_path().filename() == "visual") {
    return path;
  }
  const fs::path candidate = path.parent_path() / "visual" / path.filename();
  std::error_code error;
  return fs::is_regular_file(candidate, error) ? candidate : path;
}

}  // namespace

bool is_binary_stl(const std::string & path)
{
  return is_binary_stl_impl(fs::path(path), nullptr);
}

std::string amphix_visual_mesh(const std::string & path, const std::string & output_directory)
{
  const fs::path source_path(path);
  std::uint32_t triangle_count = 0;
  if (!is_binary_stl_impl(source_path, &triangle_count)) {
    return path;  // AmphiX already supports ASCII STL.
  }

  const fs::path destination = fs::path(output_directory) / (source_path.stem().string() + ".obj");
  std::error_code error;
  if (fs::is_regular_file(destination, error)) {
    return destination.string();
  }

  std::ifstream source(source_path, std::ios::binary);
  if (!source) {
    throw std::runtime_error("Cannot read binary STL: " + path);
  }
  source.seekg(84, std::ios::beg);

  const fs::path temporary = fs::path(destination).concat(".tmp");
  std::ofstream target(temporary, std::ios::trunc);
  if (!target) {
    throw std::runtime_error("Cannot write OBJ: " + temporary.string());
  }

  char facet[50];
  for (std::uint32_t triangle = 0; triangle < triangle_count; ++triangle) {
    source.read(facet, sizeof(facet));
    if (source.gcount() != static_cast<std::streamsize>(sizeof(facet))) {
      throw std::runtime_error("Truncated binary STL: " + path);
    }
    float values[12];
    std::memcpy(values, facet, sizeof(values));  // '<12fH'
    const std::uint32_t first = triangle * 3 + 1;
    const std::uint32_t normal = triangle + 1;
    char line[256];
    std::snprintf(
      line, sizeof(line), "vn %.9g %.9g %.9g\n", values[0], values[1], values[2]);
    target << line;
    std::snprintf(
      line, sizeof(line), "v %.9g %.9g %.9g\n", values[3], values[4], values[5]);
    target << line;
    std::snprintf(
      line, sizeof(line), "v %.9g %.9g %.9g\n", values[6], values[7], values[8]);
    target << line;
    std::snprintf(
      line, sizeof(line), "v %.9g %.9g %.9g\n", values[9], values[10], values[11]);
    target << line;
    std::snprintf(
      line, sizeof(line), "f %u//%u %u//%u %u//%u\n",
      first, normal, first + 1, normal, first + 2, normal);
    target << line;
  }
  target.close();
  if (!target) {
    throw std::runtime_error("Failed writing OBJ: " + temporary.string());
  }
  fs::rename(temporary, destination, error);
  if (error) {
    fs::remove(temporary, error);
    throw std::runtime_error("Cannot finalize OBJ: " + destination.string());
  }
  return destination.string();
}

UrdfVisuals visuals_from_urdf(const std::string & description)
{
  tinyxml2::XMLDocument document;
  if (document.Parse(description.c_str(), description.size()) != tinyxml2::XML_SUCCESS) {
    throw std::runtime_error("Cannot parse the robot description");
  }
  const tinyxml2::XMLElement * robot = document.FirstChildElement("robot");
  if (robot == nullptr) {
    throw std::runtime_error("Robot description has no <robot> element");
  }

  UrdfVisuals result;
  for (const tinyxml2::XMLElement * joint = robot->FirstChildElement("joint"); joint != nullptr;
    joint = joint->NextSiblingElement("joint"))
  {
    const char * type = joint->Attribute("type");
    if (type != nullptr && std::strcmp(type, "fixed") != 0) {
      const char * name = joint->Attribute("name");
      if (name != nullptr) {
        result.active_joints.emplace_back(name);
      }
    }
  }

  for (const tinyxml2::XMLElement * link = robot->FirstChildElement("link"); link != nullptr;
    link = link->NextSiblingElement("link"))
  {
    const tinyxml2::XMLElement * first_visual = link->FirstChildElement("visual");
    if (first_visual == nullptr) {
      continue;
    }
    if (first_visual->NextSiblingElement("visual") != nullptr) {
      const char * link_name = link->Attribute("name");
      throw std::runtime_error(
              std::string("Expected one visual for ASR-SDM link ") +
              (link_name != nullptr ? link_name : ""));
    }
    const tinyxml2::XMLElement * geometry = first_visual->FirstChildElement("geometry");
    const tinyxml2::XMLElement * mesh =
      geometry != nullptr ? geometry->FirstChildElement("mesh") : nullptr;
    if (mesh == nullptr) {
      throw std::runtime_error("ASR-SDM kinematic display supports mesh visuals only");
    }

    std::string filename = mesh->Attribute("filename") != nullptr ? mesh->Attribute("filename") : "";
    if (filename.rfind("package://", 0) == 0) {
      filename = package_path(filename);
    }
    const fs::path path(filename);
    std::error_code error;
    if (!path.is_absolute() || !fs::is_regular_file(path, error)) {
      throw std::runtime_error("Visual mesh does not exist: " + filename);
    }

    const std::array<double, 3> scale =
      parse_triple(mesh->Attribute("scale") != nullptr ? mesh->Attribute("scale") : "1 1 1",
      "visual scale");
    if (scale[0] <= 0.0 || scale[1] <= 0.0 || scale[2] <= 0.0 ||
      std::max({scale[0], scale[1], scale[2]}) - std::min({scale[0], scale[1], scale[2]}) > 1.0e-12)
    {
      throw std::runtime_error("Expected finite uniform visual scale");
    }

    const tinyxml2::XMLElement * origin = first_visual->FirstChildElement("origin");
    const std::string xyz_text =
      origin != nullptr && origin->Attribute("xyz") != nullptr ? origin->Attribute("xyz") : "0 0 0";
    const std::string rpy_text =
      origin != nullptr && origin->Attribute("rpy") != nullptr ? origin->Attribute("rpy") : "0 0 0";
    parse_triple(xyz_text, "visual origin");
    parse_triple(rpy_text, "visual origin");

    Visual visual;
    visual.link_name = link->Attribute("name") != nullptr ? link->Attribute("name") : "";
    visual.mesh_path = path.string();
    visual.scale = scale[0];
    visual.xyz = xyz_text;
    visual.rpy = rpy_text;
    result.visuals.push_back(std::move(visual));
  }

  if (result.visuals.size() != kExpectedVisuals ||
    result.active_joints.size() != kExpectedActiveJoints)
  {
    std::ostringstream message;
    message << "Expected ASR-SDM " << kExpectedVisuals << " visuals/" << kExpectedActiveJoints
            << " joints, got " << result.visuals.size() << '/' << result.active_joints.size();
    throw std::runtime_error(message.str());
  }
  return result;
}

std::string make_scene(
  const std::string & description, const std::string & proxy, const std::string & mesh_directory)
{
  const UrdfVisuals parsed = visuals_from_urdf(description);

  fs::path proxy_path(proxy);
  if (proxy.empty()) {
    proxy_path = fs::path(ament_index_cpp::get_package_share_directory("asr_sdm_amphix_kinematic")) /
      "data/physical_proxy.obj";
  }
  std::error_code error;
  if (!fs::is_regular_file(proxy_path, error)) {
    throw std::runtime_error("Missing tiny animated physical proxy: " + proxy_path.string());
  }
  if (!mesh_directory.empty()) {
    fs::create_directories(mesh_directory, error);
  }

  std::unordered_map<std::string, std::string> converted;

  tinyxml2::XMLDocument document;
  tinyxml2::XMLElement * root = document.NewElement("scenario");
  document.InsertFirstChild(root);

  tinyxml2::XMLElement * environment = root->InsertNewChildElement("environment");
  tinyxml2::XMLElement * ned = environment->InsertNewChildElement("ned");
  ned->SetAttribute("latitude", "56.136459");
  ned->SetAttribute("longitude", "-2.706819");
  tinyxml2::XMLElement * ocean = environment->InsertNewChildElement("ocean");
  tinyxml2::XMLElement * water = ocean->InsertNewChildElement("water");
  water->SetAttribute("density", "1000.0");
  water->SetAttribute("jerlov", "0.15");
  ocean->InsertNewChildElement("waves")->SetAttribute("height", "0.0");
  ocean->InsertNewChildElement("particles")->SetAttribute("enabled", "true");
  tinyxml2::XMLElement * atmosphere = environment->InsertNewChildElement("atmosphere");
  tinyxml2::XMLElement * sun = atmosphere->InsertNewChildElement("sun");
  sun->SetAttribute("azimuth", "45.0");
  sun->SetAttribute("elevation", "90.0");

  tinyxml2::XMLElement * materials = root->InsertNewChildElement("materials");
  tinyxml2::XMLElement * material = materials->InsertNewChildElement("material");
  material->SetAttribute("name", "KinematicVisual");
  material->SetAttribute("density", "1000");
  material->SetAttribute("restitution", "0");

  tinyxml2::XMLElement * looks = root->InsertNewChildElement("looks");
  tinyxml2::XMLElement * look = looks->InsertNewChildElement("look");
  look->SetAttribute("name", "asr_sdm_gray");
  look->SetAttribute("rgb", "0.678431 0.709804 0.741176");
  look->SetAttribute("roughness", "0.5");

  for (const Visual & visual : parsed.visuals) {
    std::string filename = visual.mesh_path;
    if (!mesh_directory.empty()) {
      // Prefer the decimated display mesh: integration-owned copy first, then the
      // upstream meshes/visual variant, and only fall back to the full-resolution mesh.
      fs::path source = proxy_path.parent_path() / fs::path(visual.mesh_path).filename();
      if (!fs::is_regular_file(source, error)) {
        source = decimated_mesh(fs::path(visual.mesh_path));
      }
      const std::string key = source.string();
      auto existing = converted.find(key);
      if (existing == converted.end()) {
        existing = converted.emplace(key, amphix_visual_mesh(key, mesh_directory)).first;
      }
      filename = existing->second;
    }

    tinyxml2::XMLElement * entity = root->InsertNewChildElement("animated");
    entity->SetAttribute("name", ("asr_sdm_kinematic/" + visual.link_name).c_str());
    entity->SetAttribute("type", "model");
    entity->SetAttribute("collisions", "false");

    tinyxml2::XMLElement * physical = entity->InsertNewChildElement("physical");
    tinyxml2::XMLElement * physical_mesh = physical->InsertNewChildElement("mesh");
    physical_mesh->SetAttribute("filename", proxy_path.string().c_str());
    physical_mesh->SetAttribute("scale", "1");
    tinyxml2::XMLElement * physical_origin = physical->InsertNewChildElement("origin");
    physical_origin->SetAttribute("xyz", "0 0 0");
    physical_origin->SetAttribute("rpy", "0 0 0");

    tinyxml2::XMLElement * visual_element = entity->InsertNewChildElement("visual");
    tinyxml2::XMLElement * visual_mesh = visual_element->InsertNewChildElement("mesh");
    visual_mesh->SetAttribute("filename", filename.c_str());
    visual_mesh->SetAttribute("scale", format_double(visual.scale).c_str());
    tinyxml2::XMLElement * visual_origin = visual_element->InsertNewChildElement("origin");
    visual_origin->SetAttribute("xyz", visual.xyz.c_str());
    visual_origin->SetAttribute("rpy", visual.rpy.c_str());

    entity->InsertNewChildElement("material")->SetAttribute("name", "KinematicVisual");
    entity->InsertNewChildElement("look")->SetAttribute("name", "asr_sdm_gray");

    tinyxml2::XMLElement * trajectory = entity->InsertNewChildElement("trajectory");
    trajectory->SetAttribute("type", "manual");
    // Park until the first complete source state, rather than overlap at the origin.
    tinyxml2::XMLElement * keypoint = trajectory->InsertNewChildElement("keypoint");
    keypoint->SetAttribute("time", "0");
    keypoint->SetAttribute("xyz", "0 0 100");
    keypoint->SetAttribute("rpy", "0 0 0");

    entity->InsertNewChildElement("ros_subscriber")
      ->SetAttribute("topic", ("/asr_sdm/kinematic/link_pose/" + visual.link_name).c_str());

    if (visual.link_name == "screwdrive_segment_0") {
      tinyxml2::XMLElement * sensor = entity->InsertNewChildElement("sensor");
      sensor->SetAttribute("name", "pressure");
      sensor->SetAttribute("type", "pressure");
      sensor->SetAttribute("rate", "10");
      tinyxml2::XMLElement * sensor_origin = sensor->InsertNewChildElement("origin");
      sensor_origin->SetAttribute("xyz", "0 0 0");
      sensor_origin->SetAttribute("rpy", "0 0 0");
      sensor->InsertNewChildElement("ros_publisher")
        ->SetAttribute("topic", "/asr_sdm/kinematic/pressure");
    }
  }

  tinyxml2::XMLPrinter printer(nullptr, /*compact=*/ false, /*depth=*/ 2);
  document.Print(&printer);
  return std::string("<?xml version='1.0' encoding='utf-8'?>\n") + printer.CStr();
}

}  // namespace asr_sdm_amphix_kinematic
