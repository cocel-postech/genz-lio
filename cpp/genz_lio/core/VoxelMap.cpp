// This file is part of GenZ-LIO, released under the GNU GPL v2.
#include "VoxelMap.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace genz_lio {

std::atomic<int> g_plane_id{0};

VoxelSettings::VoxelSettings(int depth, const std::vector<int> &thresholds, int max_points,
                             int max_mature_points, float planar_threshold, double voxel_size,
                             int max_candidates, int reduction_ratio, bool hybrid)
    : depth(depth), max_points(max_points), max_mature_points(max_mature_points),
      planar_threshold(planar_threshold), hybrid(hybrid) {
  // Depth zero still has a root and uses the first threshold. Keep the
  // configured depth for the original root-only search and display rules.
  const int count = std::max(1, depth);
  if (static_cast<std::size_t>(count) > thresholds.size())
    throw std::invalid_argument("mapping.layer_point_size needs one threshold per octree layer");
  layers.reserve(count);
  for (int i = 0; i < count; ++i) {
    const int budget = std::max(static_cast<int>(max_candidates / std::pow(reduction_ratio, i)), 1);
    const double edge = voxel_size / std::pow(2.0, i);
    layers.push_back({thresholds[i], budget, edge * edge / budget});
  }
}

namespace {

Vec3 rootCenter(const VoxelKey &key, float edge) {
  return Vec3((0.5 + key.x) * edge, (0.5 + key.y) * edge, (0.5 + key.z) * edge);
}

OctoTree &rootFor(VoxelMapType &map, const Vec3 &point, float edge,
                  const std::shared_ptr<const VoxelSettings> &settings) {
  const VoxelKey key(point / edge);
  auto &root = map[key];
  if (!root) {
    root = new OctoTree(0, settings);
    root->quater_length_ = edge / 4;
    Eigen::Map<Vec3>(root->voxel_center_) = rootCenter(key, edge);
  }
  return *root;
}

}  // namespace

double computeMotionThreshold(const Eigen::Quaterniond &rot, const Vec3 &pos, const double max_range_motion, const Vec3 query)
{
  // Derives the point-to-point threshold from each point's range, clamped so that
// distant returns do not open up an unbounded search radius.
  // Unlike KISS-ICP, which uses the maximum range, the rotation term is scaled by
// the range of the query point itself.
  const double range_query = std::clamp(query.norm(), 0.1, max_range_motion);
  const double theta = Eigen::AngleAxisd(rot).angle();
  const double delta_rot = 2.0 * range_query * std::sin(theta / 2.0);
  const double delta_trans = pos.norm();

  return (delta_trans + delta_rot)*(delta_trans + delta_rot);
}

void buildVoxelMap(const std::vector<PointWithCov> &input_points, // pv_list
                   const float voxel_size, // max_voxel_size
                   const int max_layer, // max_layer (2~4)
                   const std::vector<int> &layer_point_size, // layer_size ([5, 5, 5, 5, 5])
                   const int max_points_size, // max_points_size (1000)
                   const int max_mature_points_size, // max_mature_points_size (1000)                
                   const float planer_threshold, // min_eigen_value (0.01)
                   const int max_points_per_voxel,
                   const int reduction_ratio,
                   const bool hybrid_metric_enabled,
                   tsl::robin_map<VoxelKey, OctoTree *, VoxelHash> &feat_map) {

  const auto settings = std::make_shared<const VoxelSettings>(
      max_layer, layer_point_size, max_points_size, max_mature_points_size,
      planer_threshold, voxel_size, max_points_per_voxel, reduction_ratio, hybrid_metric_enabled);
  for (const auto &p : input_points)
    rootFor(feat_map, p.point, voxel_size, settings).addSample(p);

  for (auto iter = feat_map.begin(); iter != feat_map.end(); ++iter) {
    iter->second->initialize();
  }
}

void updateVoxelMap(const std::vector<PointWithCov> &input_points,
                    const float voxel_size, const int max_layer,
                    const std::vector<int> &layer_point_size,
                    const int max_points_size,
                    const int max_mature_points_size,
                    const float planer_threshold,
                    const int max_points_per_voxel,
                    const int reduction_ratio,
                    const double hybrid_metric_enabled,
                    tsl::robin_map<VoxelKey, OctoTree *, VoxelHash> &feat_map) {
  const auto settings = std::make_shared<const VoxelSettings>(
      max_layer, layer_point_size, max_points_size, max_mature_points_size,
      planer_threshold, voxel_size, max_points_per_voxel, reduction_ratio, hybrid_metric_enabled);
  for (const auto &p : input_points)
    rootFor(feat_map, p.point, voxel_size, settings).update(p);
}

void removePointsFarFromLocation(const Vec3 &pos,
                                 tsl::robin_map<VoxelKey, OctoTree *, VoxelHash> &feat_map,
                                 const double max_distance,
                                 std::vector<VoxelKey> *removed, float root_edge) {
    const auto squared_max_distance = max_distance * max_distance;
    for (auto it = feat_map.begin(); it != feat_map.end();) {
        const auto &[voxel, current_octo] = *it;
        // Uniform maps can use the original key arithmetic. Avoid a random
        // access to every root on each scan. Keep the stored-centre path
        // for callers that supply their own cells.
        const auto pt = root_edge > 0 ? rootCenter(voxel, root_edge)
                                      : Vec3(current_octo->voxel_center_);
        if ((pt - pos).squaredNorm() >= (squared_max_distance)) {
            if (removed) removed->push_back(voxel);
            delete  current_octo;
            it = feat_map.erase(it);
        } else {
            ++it;
        }
    }
}

Mat3 computeBodyCovariance(Eigen::Vector3d &pb, const float range_inc, const float degree_inc)
{
  float range = sqrt(pb[0] * pb[0] + pb[1] * pb[1] + pb[2] * pb[2]);
  float range_var = range_inc * range_inc;
  Eigen::Matrix2d direction_var;
  direction_var << pow(sin(degToRad(degree_inc)), 2), 0, 0,
      pow(sin(degToRad(degree_inc)), 2);
  if (!(range > 0.0f)) return Mat3::Zero();
  Eigen::Vector3d direction(pb);
  direction.normalize();
  Eigen::Matrix3d direction_hat;
  direction_hat << 0, -direction(2), direction(1), direction(2), 0,
      -direction(0), -direction(1), direction(0), 0;
  // Any orthonormal basis of the plane normal to `direction` gives the same
  // covariance below, because direction_var is isotropic and N * N^T is then the
  // projector onto that plane. The reference built base_vector1 as
  // (1, 1, -(dx + dy) / dz), which divides by zero for a point lying exactly in
  // the sensor's z = 0 plane; Livox scan patterns produce those, and the
  // resulting NaN covariance propagates into the ESIKF. Cross with whichever
  // axis `direction` leans on least instead, which never degenerates.
  Eigen::Vector3d axis = Eigen::Vector3d::UnitX();
  const Eigen::Vector3d abs_direction = direction.cwiseAbs();
  if (abs_direction.y() <= abs_direction.x() && abs_direction.y() <= abs_direction.z()) {
    axis = Eigen::Vector3d::UnitY();
  } else if (abs_direction.z() <= abs_direction.x() && abs_direction.z() <= abs_direction.y()) {
    axis = Eigen::Vector3d::UnitZ();
  }
  Eigen::Vector3d base_vector1 = direction.cross(axis);
  base_vector1.normalize();
  Eigen::Vector3d base_vector2 = base_vector1.cross(direction);
  base_vector2.normalize();
  Eigen::Matrix<double, 3, 2> N;
  N << base_vector1(0), base_vector2(0), base_vector1(1), base_vector2(1),
      base_vector1(2), base_vector2(2);
  Eigen::Matrix<double, 3, 2> A = range * direction_hat * N;
  return direction * range_var * direction.transpose() +
        A * direction_var * A.transpose();
}

}  // namespace genz_lio
