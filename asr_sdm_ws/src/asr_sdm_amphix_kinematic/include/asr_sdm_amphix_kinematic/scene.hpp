// Describe visuals from the original URDF; all joint FK remains in RSP.
#ifndef ASR_SDM_AMPHIX_KINEMATIC__SCENE_HPP_
#define ASR_SDM_AMPHIX_KINEMATIC__SCENE_HPP_

#include <array>
#include <string>
#include <vector>

namespace asr_sdm_amphix_kinematic
{

struct Visual
{
  std::string link_name;
  std::string mesh_path;
  double scale;
  std::string xyz;  // kept verbatim from the URDF, like the original Python emitter
  std::string rpy;
};

struct UrdfVisuals
{
  std::vector<Visual> visuals;
  std::vector<std::string> active_joints;
};

/// Parse the expanded URDF and return per-link visuals plus non-fixed joint names.
/// Throws std::runtime_error when the robot does not match the ASR-SDM contract.
UrdfVisuals visuals_from_urdf(const std::string & description);

/// True when @p path holds a binary STL (not ASCII, which AmphiX already accepts).
bool is_binary_stl(const std::string & path);

/// Convert a binary STL to the OBJ subset AmphiX understands.
/// Returns @p path unchanged for ASCII STL or for files that are not STL at all.
std::string amphix_visual_mesh(const std::string & path, const std::string & output_directory);

/// Build the AmphiX .scn document for the given URDF.
/// @param proxy  tiny animated physical proxy mesh; empty means the package default.
/// @param mesh_directory  when non-empty, converted meshes are written here.
std::string make_scene(
  const std::string & description,
  const std::string & proxy = "",
  const std::string & mesh_directory = "");

}  // namespace asr_sdm_amphix_kinematic

#endif  // ASR_SDM_AMPHIX_KINEMATIC__SCENE_HPP_
