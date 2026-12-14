// This file is part of GenZ-LIO, released under the GNU GPL v2.
//
// Probabilistic voxel map: an octree per root voxel whose cells fit local
// planes and carry the uncertainty of those planes, inherited from VoxelMap and
// PV-LIO. Cells that fail the planarity test are subdivided, and the points
// they hold are what the point-to-point metric matches against.
#pragma once

#include "Config.hpp"
#include "SO3Math.hpp"
#include "Types.hpp"

#include <tsl/robin_map.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <memory>
#include <utility>
#include <limits>
#include <variant>
#include <vector>

namespace genz_lio {

using VoxelMapType = tsl::robin_map<VoxelKey, class OctoTree *, VoxelHash>;

/// Identifiers handed to newly fitted planes. Atomic because cells are fitted
/// from several threads while the map is updated.
extern std::atomic<int> g_plane_id;

/// Minimum number of neighbours a cell needs before a plane is worth fitting.
constexpr int kNumMatchPoints = 5;
constexpr double degToRad(const double degrees) { return degrees * M_PI / 180.0; }

/// Immutable fitting policy, shared by the roots created in one update
/// and by their descendants. Spacing and candidate budgets depend only on depth.
struct VoxelSettings {
  struct Layer {
    int min_points;
    int max_candidates;
    double squared_spacing;
  };

  int depth;
  int max_points;
  int max_mature_points;
  float planar_threshold;
  bool hybrid;
  std::vector<Layer> layers;

  VoxelSettings(int depth, const std::vector<int> &thresholds, int max_points,
                int max_mature_points, float planar_threshold, double voxel_size,
                int max_candidates, int reduction_ratio, bool hybrid);
};

class OctoTree {
public:
  using Children = std::array<OctoTree *, 8>;
  using Indices = std::vector<std::size_t>;
  using Candidates = std::vector<MapPoint>;

  double voxel_center_[3] = {};
  Plane *plane_ptr_ = nullptr;
  // A split cell no longer fits points. Its rejected fit normally has
  // all-zero uncertainty, and the remaining fields still feed ROS markers.
  struct Branch {
    Children children{};
    PlaneFit fit;
  };
  std::unique_ptr<Branch> branch_;
  int max_layer_;
  int layer_;
  bool init_octo_ = false;
  bool init_grids_ = false;
  bool update_enable_ = true;
  float quater_length_ = 0;
  std::vector<MapPoint> temp_points_;
  std::variant<Indices, Candidates> grid_;
  std::shared_ptr<const VoxelSettings> settings_;
  int all_points_num_ = 0;
  int new_points_num_ = 0;
  static constexpr int update_size_threshold_ = 5;

  // While a leaf is collecting samples, its centre representative is one of
  // those samples. An index survives vector growth. Only a frozen leaf needs
  // an independent copy, since it can still receive a closer point.
  std::size_t center_index_ = std::numeric_limits<std::size_t>::max();
  std::unique_ptr<MapPoint> frozen_center_;

  OctoTree(int layer, std::shared_ptr<const VoxelSettings> settings)
      : max_layer_(settings->depth), layer_(layer),
        settings_(std::move(settings)) {}

  OctoTree(int max_layer, int layer, const std::vector<int> &thresholds,
           int max_points, int max_mature_points, float planar_threshold,
           double voxel_size, int max_candidates, int reduction_ratio, bool hybrid)
      : OctoTree(layer, std::make_shared<const VoxelSettings>(
            max_layer, thresholds, max_points, max_mature_points, planar_threshold,
            voxel_size, max_candidates, reduction_ratio, hybrid)) {}

  const VoxelSettings::Layer &policy() const { return settings_->layers[layer_]; }

  bool isPlanar() const { return plane_ptr_ && plane_ptr_->is_plane; }

  const PlaneFit &fit() const {
    static const PlaneFit empty;
    if (plane_ptr_) return *plane_ptr_;
    return branch_ ? branch_->fit : empty;
  }

  // Snapshots and visualization can ask for the original full record.
  Plane plane() const {
    if (plane_ptr_) return *plane_ptr_;
    Plane result;
    static_cast<PlaneFit &>(result) = fit();
    return result;
  }

  const Children &children() const {
    static const Children empty{};
    return branch_ ? branch_->children : empty;
  }

  const MapPoint &centerPoint() const {
    static const MapPoint origin;
    if (frozen_center_) return *frozen_center_;
    return center_index_ < temp_points_.size() ? temp_points_[center_index_] : origin;
  }

  // Grow dense cells in smaller steps. The budget bounds spare capacity,
  // never the number of incoming points (a seed scan may exceed it).
  static void append(std::vector<MapPoint> &points, const MapPoint &p, std::size_t budget) {
    const std::size_t n = points.size();
    if (n == points.capacity()) {
      const std::size_t increment = n < 2 ? 1 : std::max<std::size_t>(2, n / 4);
      points.reserve(n + (n < budget ? std::min(budget - n, increment) : increment));
    }
    points.push_back(p);
  }

  bool nearerCenter(const MapPoint &p) const {
    const Vec3 center(voxel_center_);
    return (p.point - center).squaredNorm() < (centerPoint().point - center).squaredNorm();
  }

  void addSample(const MapPoint &p) {
    const bool closer = nearerCenter(p);
    append(temp_points_, p, settings_->max_points);
    if (closer) center_index_ = temp_points_.size() - 1;
    ++new_points_num_;
  }

  void releaseSamples() {
    if (temp_points_.empty()) return;
    if (init_grids_) detachCandidates();
    if (!frozen_center_) frozen_center_ = std::make_unique<MapPoint>(centerPoint());
    std::vector<MapPoint>().swap(temp_points_);
  }

  // A frozen leaf still needs its samples if it may refit with outliers,
  // or if they are the only source of visualization points.
  void releaseUnusedSamples() {
    if (update_enable_ || temp_points_.empty() || !init_grids_ || !candidateCount()) return;
    if (isPlanar() && settings_->max_mature_points != settings_->max_points &&
        all_points_num_ < settings_->max_mature_points) return;
    releaseSamples();
  }

  ~OctoTree() {
    delete plane_ptr_;
    if (branch_) {
      for (auto *child : branch_->children) delete child;
    }
  }

  static const Mat3 &sampleCovariance(const PointWithCov &p) { return p.cov; }
  static Mat3 sampleCovariance(const MapPoint &p) { return p.cov.matrix(); }

  /**
   * Fits a plane to `points`: the centre, the covariance and its eigenvalues and
   * eigenvectors, from which the normal and the remaining plane parameters
   * (d, radius, and the uncertainty of the plane itself) follow.
   *
   * @param points          points with their per-point measurement covariance
   * @param plane           plane to fit
   * @param new_points_num  how many of the points at the end are newly arrived
   */
  template <typename StoredPoint>
  void initPlane(const std::vector<StoredPoint> &points, Plane *&plane, const int new_points_num) {
    if (!plane) plane = new Plane;
    plane->plane_cov = Eigen::Matrix<double, 6, 6>::Zero();

    // Fold only the newly arrived points into the existing centre and covariance.
    if (plane->is_init) {
      plane->covariance += plane->center * plane->center.transpose();
      plane->covariance *= plane->points_size;

      plane->center *= plane->points_size;
    }

    plane->normal = Vec3::Zero();
    plane->points_size = points.size();
    plane->radius = 0;

    // Accumulate only the new points.
    for (int i = points.size() - new_points_num; i < points.size(); ++i) {
      const auto &point = points[i].point;
      plane->center += point;
      plane->covariance += point * point.transpose();
    }
    plane->center = plane->center / plane->points_size;
    plane->covariance = plane->covariance / plane->points_size -
                        plane->center * plane->center.transpose();

    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> es(plane->covariance);
    if (es.info() != Eigen::Success || !es.eigenvalues().allFinite()) {
      plane->is_plane = false;
      plane->is_init = true;
      return;
    }
    Eigen::Matrix3cd evecs = es.eigenvectors();
    Eigen::Vector3cd evals = es.eigenvalues();
    Eigen::Vector3d evalsReal;
    evalsReal = evals.real();

    // SelfAdjointEigenSolver sorts eigenvalues. Searching for min/max indices
    // independently can select the same index when all eigenvalues coincide.
    constexpr int evalsMin = 0, evalsMid = 1, evalsMax = 2;

    Eigen::Vector3d evecMin = evecs.real().col(evalsMin);
    Eigen::Vector3d evecMid = evecs.real().col(evalsMid);
    Eigen::Vector3d evecMax = evecs.real().col(evalsMax);


    Eigen::Matrix3d J_Q;
    J_Q << 1.0 / plane->points_size, 0, 0, 
           0, 1.0 / plane->points_size, 0, 
           0, 0, 1.0 / plane->points_size;

    // A line or repeated point has no identifiable plane normal. Require a
    // numerically resolved eigengap before dividing by it in the normal Jacobian.
    const double eigengap_tolerance = 64 * std::numeric_limits<double>::epsilon() *
                                      std::max(1.0, evalsReal.cwiseAbs().maxCoeff());
    bool estimate_plane = (evalsReal(evalsMin) < settings_->planar_threshold) &&
                          (evalsReal(evalsMid) - evalsReal(evalsMin) > eigengap_tolerance);
    if (estimate_plane) {
      for (int i = 0; i < points.size(); i++) {
        Eigen::Matrix<double, 6, 3> J;
        Eigen::Matrix3d F;
        for (int m = 0; m < 3; m++) {
          if (m != (int)evalsMin) {
            Eigen::Matrix<double, 1, 3> F_m =
                (points[i].point - plane->center).transpose() /
                ((plane->points_size) * (evalsReal[evalsMin] - evalsReal[m])) *
                (evecs.real().col(m) * evecs.real().col(evalsMin).transpose() +
                 evecs.real().col(evalsMin) * evecs.real().col(m).transpose());
            F.row(m) = F_m;
          } else {
            Eigen::Matrix<double, 1, 3> F_m;
            F_m << 0, 0, 0;
            F.row(m) = F_m;
          }
        }
        J.block<3, 3>(0, 0) = evecs.real() * F;
        J.block<3, 3>(3, 0) = J_Q;
        plane->plane_cov += J * sampleCovariance(points[i]) * J.transpose();
      }

      plane->normal << evecs.real()(0, evalsMin), evecs.real()(1, evalsMin),
          evecs.real()(2, evalsMin);
      plane->y_normal << evecs.real()(0, evalsMid), evecs.real()(1, evalsMid),
          evecs.real()(2, evalsMid);
      plane->x_normal << evecs.real()(0, evalsMax), evecs.real()(1, evalsMax),
          evecs.real()(2, evalsMax);
      plane->min_eigen_value = evalsReal(evalsMin);
      plane->mid_eigen_value = evalsReal(evalsMid);
      plane->max_eigen_value = evalsReal(evalsMax);
      plane->radius = sqrt(std::max(0.0, evalsReal(evalsMax)));
      plane->d = -(plane->normal(0) * plane->center(0) +
                   plane->normal(1) * plane->center(1) +
                   plane->normal(2) * plane->center(2));
      plane->is_plane = plane->plane_cov.allFinite();

      if (plane->last_update_points_size == 0) {
        plane->last_update_points_size = plane->points_size;
        plane->is_update = true;
      } else if (plane->points_size - plane->last_update_points_size > 100) {
        plane->last_update_points_size = plane->points_size;
        plane->is_update = true;
      }
      if (!plane->is_init) {
        plane->id = g_plane_id;
        g_plane_id++;
        plane->is_init = true;
      }

    } else {
      if (!plane->is_init) {
        plane->id = g_plane_id;
        g_plane_id++;
        plane->is_init = true;
      }
      if (plane->last_update_points_size == 0) {
        plane->last_update_points_size = plane->points_size;
        plane->is_update = true;
      } else if (plane->points_size - plane->last_update_points_size > 100) {
        plane->last_update_points_size = plane->points_size;
        plane->is_update = true;
      }
      plane->is_plane = false;
      plane->normal << evecs.real()(0, evalsMin), evecs.real()(1, evalsMin),
          evecs.real()(2, evalsMin);
      plane->y_normal << evecs.real()(0, evalsMid), evecs.real()(1, evalsMid),
          evecs.real()(2, evalsMid);
      plane->x_normal << evecs.real()(0, evalsMax), evecs.real()(1, evalsMax),
          evecs.real()(2, evalsMax);
      plane->min_eigen_value = evalsReal(evalsMin);
      plane->mid_eigen_value = evalsReal(evalsMid);
      plane->max_eigen_value = evalsReal(evalsMax);
      plane->radius = sqrt(std::max(0.0, evalsReal(evalsMax)));
      plane->d = -(plane->normal(0) * plane->center(0) +
                   plane->normal(1) * plane->center(1) +
                   plane->normal(2) * plane->center(2));
    }
  }

  // Growing leaves already own every candidate in the fit buffer. Keep
  // indices until candidates start outliving (or diverging from) the samples.
  std::size_t candidateCount() const {
    return std::visit([](const auto &v) { return v.size(); }, grid_);
  }

  const MapPoint &candidate(std::size_t i) const {
    if (const auto *indices = std::get_if<Indices>(&grid_))
      return temp_points_[(*indices)[i]];
    return std::get<Candidates>(grid_)[i];
  }

  std::size_t displayCount() const {
    const auto count = candidateCount();
    return count ? count : temp_points_.size();
  }

  const MapPoint &displayPoint(std::size_t i) const {
    return candidateCount() ? candidate(i) : temp_points_[i];
  }

  void detachCandidates() {
    if (const auto *indices = std::get_if<Indices>(&grid_)) {
      Candidates points;
      points.reserve(indices->size());
      for (const auto index : *indices) points.push_back(temp_points_[index]);
      grid_ = std::move(points);
    }
  }

  void initCandidatePoints() {
    grid_.emplace<Indices>();
    for (std::size_t i = 0; i < temp_points_.size(); ++i) {
      if (candidateCount() == policy().max_candidates) break;
      updateCandidatePoint(temp_points_[i], i);
    }
    init_grids_ = true;
  }

  void updateCandidatePoint(const MapPoint &point,
                            std::size_t index = std::numeric_limits<std::size_t>::max()) {
    const auto count = candidateCount();
    const auto &layer = policy();
    if (count == layer.max_candidates) return;
    for (std::size_t i = 0; i < count; ++i)
      if ((candidate(i).point - point.point).squaredNorm() < layer.squared_spacing) return;

    if (index < temp_points_.size() && std::holds_alternative<Indices>(grid_)) {
      std::get<Indices>(grid_).push_back(index);
    } else {
      detachCandidates();
      append(std::get<Candidates>(grid_), point, policy().max_candidates);
    }
  }

  void clearCandidatePoints() {
    grid_.emplace<Indices>();
    init_grids_ = false;
  }

  void initialize(bool inherited = false) {
    if (temp_points_.size() <= policy().min_points) return;
    initPlane(temp_points_, plane_ptr_, new_points_num_);
    if (isPlanar()) {
      // A batch inherited from a split parent seeds the fit but does not
      // consume the child's online update budget.
      if (!inherited && temp_points_.size() > settings_->max_points) update_enable_ = false;
    } else {
      subdivide();
    }
    if (settings_->hybrid && (isPlanar() || layer_ == max_layer_ - 1)) initCandidatePoints();
    init_octo_ = true;
    new_points_num_ = 0;
    releaseUnusedSamples();
  }

  OctoTree &childFor(const Vec3 &point) {
    const int x = point.x() > voxel_center_[0];
    const int y = point.y() > voxel_center_[1];
    const int z = point.z() > voxel_center_[2];
    if (!branch_) {
      branch_ = std::make_unique<Branch>();
      if (plane_ptr_ && !plane_ptr_->is_plane && (plane_ptr_->plane_cov.array() == 0.0).all()) {
        branch_->fit = *plane_ptr_;
        delete plane_ptr_;
        plane_ptr_ = nullptr;
      }
    }
    auto &child = branch_->children[4 * x + 2 * y + z];
    if (!child) {
      child = new OctoTree(layer_ + 1, settings_);
      child->voxel_center_[0] = voxel_center_[0] + (2 * x - 1) * quater_length_;
      child->voxel_center_[1] = voxel_center_[1] + (2 * y - 1) * quater_length_;
      child->voxel_center_[2] = voxel_center_[2] + (2 * z - 1) * quater_length_;
      child->quater_length_ = quater_length_ / 2;
    }
    return *child;
  }

  void subdivide() {
    if (layer_ >= max_layer_ - 1) return;
    for (const auto &point : temp_points_) {
      auto &child = childFor(point.point);
      // During initial subdivision the original representative is the first
      // sample in each child. Online insertions subsequently refine it.
      if (child.temp_points_.empty()) child.center_index_ = 0;
      append(child.temp_points_, point, child.settings_->max_points);
      ++child.new_points_num_;
    }
    // The parent will only dispatch queries and updates to its children.
    std::vector<MapPoint>().swap(temp_points_);
    for (auto *child : children()) {
      if (child) child->initialize(true);
    }
  }

  // Reuses the two conditions under which a point-to-plane residual is rejected.
  bool isPointOnPlane(const Plane *plane, const MapPoint &pv) {

    bool is_on_plane = false;
    const auto &point = pv.point;
    const double radius_k = 3.0;
    const double sigma_num = 3.0;


    float dis_to_plane =
        fabs(plane->normal(0) * point(0) + plane->normal(1) * point(1) +
             plane->normal(2) * point(2) + plane->d);

    float dis_to_center =
        (plane->center(0) - point(0)) * (plane->center(0) - point(0)) +
        (plane->center(1) - point(1)) * (plane->center(1) - point(1)) +
        (plane->center(2) - point(2)) * (plane->center(2) - point(2));

    float range_dis = sqrt(dis_to_center - dis_to_plane * dis_to_plane);

    if (range_dis <= radius_k * plane->radius) {
      Eigen::Matrix<double, 1, 6> J_nq;
      J_nq.block<1, 3>(0, 0) = point - plane->center;
      J_nq.block<1, 3>(0, 3) = -plane->normal;
      double sigma_l = J_nq * plane->plane_cov * J_nq.transpose();
      sigma_l += plane->normal.transpose() * pv.cov.matrix() * plane->normal;
      if (dis_to_plane < sigma_num * sqrt(sigma_l)) is_on_plane = true;
    }

    return is_on_plane;
  }

  // Once enough points have fallen outside the plane, refit the cell using them.
  void refitPlaneWithOutliers(const MapPoint &pv) {
    if (update_enable_) return;
    if (all_points_num_ >= settings_->max_mature_points) {
      releaseSamples();
      return;
    }
    if (isPointOnPlane(plane_ptr_, pv)) return;
    append(temp_points_, pv, settings_->max_mature_points);
    ++all_points_num_;
    ++new_points_num_;
    if (++plane_ptr_->num_out_of_plane > policy().min_points) {
      initPlane(temp_points_, plane_ptr_, new_points_num_);
      new_points_num_ = 0;
      plane_ptr_->num_out_of_plane = 0;
    }
  }

  void update(const MapPoint &pv) {
    if (!init_octo_) {
      ++all_points_num_;
      addSample(pv);
      initialize();
      return;
    }

    const bool planar = isPlanar();
    if (!planar && layer_ < max_layer_ - 1) {
      // A formerly planar cell can also turn non-planar during a refit.
      if (init_grids_) clearCandidatePoints();
      if (!temp_points_.empty()) std::vector<MapPoint>().swap(temp_points_);
      frozen_center_.reset();
      childFor(pv.point).update(pv);
      return;
    }

    const bool was_updating = update_enable_;
    if (was_updating) {
      ++all_points_num_;
      addSample(pv);
      if (new_points_num_ > update_size_threshold_) {
        initPlane(temp_points_, plane_ptr_, new_points_num_);
        new_points_num_ = 0;
      }
      if (all_points_num_ >= settings_->max_points) update_enable_ = false;
    } else if (nearerCenter(pv)) {
      if (!frozen_center_) frozen_center_ = std::make_unique<MapPoint>();
      *frozen_center_ = pv;
    }

    if (settings_->hybrid) {
      if (init_grids_) {
        if (was_updating) updateCandidatePoint(pv, temp_points_.size() - 1);
        else updateCandidatePoint(pv);
      } else if (!planar) initCandidatePoints();
    }
    if (planar && !was_updating && settings_->max_mature_points != settings_->max_points)
      refitPlaneWithOutliers(pv);
    releaseUnusedSamples();
  }
};

double computeMotionThreshold(const Eigen::Quaterniond &rot, const Vec3 &pos, const double max_range_motion, const Vec3 query);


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
                   tsl::robin_map<VoxelKey, OctoTree *, VoxelHash> &feat_map);

void updateVoxelMap(const std::vector<PointWithCov> &input_points,
                    const float voxel_size, const int max_layer,
                    const std::vector<int> &layer_point_size,
                    const int max_points_size,
                    const int max_mature_points_size,
                    const float planer_threshold,
                    const int max_points_per_voxel,
                    const int reduction_ratio,
                    const double hybrid_metric_enabled,
                    tsl::robin_map<VoxelKey, OctoTree *, VoxelHash> &feat_map);

void removePointsFarFromLocation(const Vec3 &pos,
                                 tsl::robin_map<VoxelKey, OctoTree *, VoxelHash> &feat_map,
                                 const double max_distance,
                                 std::vector<VoxelKey> *removed = nullptr,
                                 float root_edge = 0.0f);

// Nearest-neighbour search.

Mat3 computeBodyCovariance(Eigen::Vector3d &pb, const float range_inc, const float degree_inc);

}  // namespace genz_lio
