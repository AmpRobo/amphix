// Emit the AmphiX .scn document for an already-expanded URDF.
// xacro itself stays in the Python launch; this tool only owns the C++ scene emit.
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <string>

#include "asr_sdm_amphix_kinematic/scene.hpp"

int main(int argc, char ** argv)
{
  if (argc < 3 || argc > 4) {
    std::cerr << "usage: " << argv[0] << " <expanded.urdf> <output.scn> [mesh_directory]\n";
    return 2;
  }
  const std::string urdf_path = argv[1];
  const std::string scene_path = argv[2];
  const std::string mesh_directory = argc == 4 ? argv[3] : std::string();

  try {
    std::ifstream source(urdf_path, std::ios::binary);
    if (!source) {
      throw std::runtime_error("Cannot read URDF: " + urdf_path);
    }
    const std::string description{
      std::istreambuf_iterator<char>(source), std::istreambuf_iterator<char>()};

    const std::string scene = asr_sdm_amphix_kinematic::make_scene(
      description, std::string(), mesh_directory);

    std::ofstream target(scene_path, std::ios::binary | std::ios::trunc);
    if (!target) {
      throw std::runtime_error("Cannot write scene: " + scene_path);
    }
    target << scene;
    if (!target) {
      throw std::runtime_error("Failed writing scene: " + scene_path);
    }
  } catch (const std::exception & error) {
    std::cerr << "scene_generator: " << error.what() << '\n';
    return 1;
  }
  return 0;
}
