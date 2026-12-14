// This file is part of GenZ-LIO, released under the GNU GPL v2.
#include "core/VoxelMap.hpp"
#include "core/VoxelPrunedSearch.hpp"
#include "Check.hpp"

#include <cmath>
#include <cstdio>
#include <cstring>
#include <utility>

using namespace genz_lio;

PointWithCov sample(int i) {
    PointWithCov p;
    p.point = p.point_world = Vec3(.1 + .1 * (i % 3), .1 + .1 * ((i / 3) % 2), 0.);
    p.cov = Mat3::Identity() * 1e-4;
    p.cov_lidar = Mat3::Identity() * 2e-4;
    return p;
}

void frozenPlaneKeepsMatches(bool hybrid) {
    OctoTree cell(3, 0, {5, 5, 5}, 12, 12, .001f, 1., 128, 4, hybrid);
    cell.voxel_center_[0] = cell.voxel_center_[1] = cell.voxel_center_[2] = .5;
    cell.quater_length_ = .25;
    GENZ_CHECK(cell.plane_ptr_ == nullptr);
    GENZ_CHECK(!cell.plane().is_plane);
    for (int i = 0; i < 3; ++i) cell.update(sample(i));
    GENZ_CHECK(cell.plane_ptr_ == nullptr);
    for (int i = 3; i < 12; ++i) cell.update(sample(i));
    GENZ_CHECK(cell.plane_ptr_ && cell.plane().is_plane && !cell.update_enable_);
    const auto center = cell.plane().center;
    const auto cov = cell.plane().plane_cov;
    // Hybrid cells have candidates; plane-only cells retain visualization samples.
    if (hybrid) GENZ_CHECK(cell.temp_points_.empty());
    else GENZ_CHECK(!cell.temp_points_.empty());
    for (int i = 12; i < 200; ++i) cell.update(sample(i));
    GENZ_CHECK((cell.plane().center - center).norm() == 0);
    GENZ_CHECK((cell.plane().plane_cov - cov).norm() == 0);
    if (hybrid) {
        auto query = sample(0);
        query.point_world.x() += .001;
        bool found = false;
        double nearest = 1;
        int count = 0;
        PointToPointMatch match;
        buildPointResidual(query, &cell, 1., found, nearest, match, count);
        GENZ_CHECK(found);
        GENZ_CHECK((match.point_cov - sample(0).cov).norm() == 0);
        GENZ_CHECK((match.cov_lidar - query.cov_lidar).norm() == 0);
    }
}

void subdivideAndPrune() {
    for (int repeat = 0; repeat < 20; ++repeat) {
        VoxelMapType map;
        std::vector<PointWithCov> points;
        for (int x = 0; x < 2; ++x) {
            for (int y = 0; y < 2; ++y) {
                for (int z = 0; z < 2; ++z) {
                    auto p = sample(0);
                    p.point = Vec3(.1 + .7 * x, .1 + .7 * y, .1 + .7 * z);
                    points.push_back(p);
                }
            }
        }
        buildVoxelMap(points, 1., 4, {5, 5, 5, 5}, 100, 100, 1e-5f, 128, 4, true, map);
        GENZ_CHECK(map.size() == 1);
        const auto *root = map.begin()->second;
        GENZ_CHECK(!root->plane().is_plane);
        GENZ_CHECK(root->plane_ptr_ == nullptr && root->branch_);
        GENZ_CHECK(root->temp_points_.capacity() == 0);
        GENZ_CHECK(root->plane().is_update && root->plane().points_size == 8);
        GENZ_CHECK(root->plane().plane_cov.isZero(0));
        for (const auto *child : root->children()) {
            GENZ_CHECK(child != nullptr);
            GENZ_CHECK(child->settings_ == root->settings_);
            GENZ_CHECK(child->plane_ptr_ == nullptr);
        }
        removePointsFarFromLocation(Vec3(1000, 1000, 1000), map, 250.);
        GENZ_CHECK(map.empty());
    }
}

void exactCovariance() {
    // One-bit asymmetry, large asymmetry and signed zero all matter.
    Mat3 small = Mat3::Identity() * .002;
    small(0, 1) = 1e-6;
    small(1, 0) = std::nextafter(small(0, 1), 1.);
    small(0, 2) = -1e-6;
    small(2, 0) = std::nextafter(small(0, 2), -1.);
    Mat3 large = small;
    large(2, 1) = -0.;
    large(1, 0) = .001;
    std::vector<StoredCovariance> values;
    for (int i = 0; i < 128; ++i) values.emplace_back(i % 2 ? small : large);
    auto copies = values;
    values.clear();
    StoredCovariance result(small);
    for (int i = 0; i < 128; ++i) {
        const auto &expected = i % 2 ? small : large;
        result = copies[i];
        GENZ_CHECK(std::memcmp(expected.data(), result.matrix().data(), 9 * sizeof(double)) == 0);
        result = std::move(copies[i]);
        GENZ_CHECK(std::memcmp(expected.data(), result.matrix().data(), 9 * sizeof(double)) == 0);
    }
}

void detachAtFreeze() {
    OctoTree cell(1, 0, {5}, 12, 12, .001f, 1., 128, 4, true);
    cell.voxel_center_[0] = cell.voxel_center_[1] = cell.voxel_center_[2] = .5;
    for (int i = 0; i < 6; ++i) cell.update(sample(i));
    GENZ_CHECK(!cell.branch_);
    GENZ_CHECK(cell.candidateCount() == 6);
    GENZ_CHECK(&cell.candidate(0) == &cell.temp_points_[0]);
    for (int i = 6; i < 12; ++i) cell.update(sample(i));
    GENZ_CHECK(cell.temp_points_.capacity() == 0);
    GENZ_CHECK(cell.candidateCount() == 6);
    for (int i = 0; i < 6; ++i) GENZ_CHECK(cell.candidate(i).point == sample(i).point);

    auto closer = sample(0);
    closer.point = closer.point_world = Vec3(.5, .5, .5);
    closer.cov(1, 2) = .123;
    cell.update(closer);
    GENZ_CHECK(cell.candidateCount() == 7);
    // The centre and last candidate tie. Test both the match and the
    // neighbour count used by the discretization uncertainty.
    bool found = false;
    int count = 0;
    double nearest = 1.;
    PointToPointMatch match;
    buildPointResidual(closer, &cell, 1., found, nearest, match, count);
    GENZ_CHECK(found && count == 8 && nearest == 0.);
    GENZ_CHECK(match.point_cov == closer.cov);
}

void frozenNonplanarLeaf() {
    OctoTree cell(1, 0, {5}, 12, 12, .001f, 1., 128, 4, true);
    for (int i = 0; i < 12; ++i) {
        auto p = sample(i);
        p.point = Vec3(.01 * i, .2, .1);
        cell.update(p);
    }
    GENZ_CHECK(!cell.isPlanar() && !cell.update_enable_);
    GENZ_CHECK(cell.temp_points_.capacity() == 0 && cell.candidateCount() > 0);
    GENZ_CHECK(cell.displayPoint(0).point == Vec3(0., .2, .1));
}

void sharedSettingsAndPruning() {
    VoxelMapType map;
    auto a = sample(0), b = a;
    a.point = Vec3(-.1, 0., 0.);
    b.point = Vec3(.1, 0., 0.);
    buildVoxelMap({a, b}, .5f, 2, {5, 5}, 100, 100, .001f, 16, 4, true, map);
    GENZ_CHECK(map.size() == 2);
    const auto *left = map.at(VoxelKey(-1, 0, 0));
    const auto *right = map.at(VoxelKey(0, 0, 0));
    GENZ_CHECK(left->settings_ == right->settings_);
    std::vector<VoxelKey> removed;
    removePointsFarFromLocation(Vec3(.25, .25, .25), map, .5, &removed, .5f);
    GENZ_CHECK(removed.size() == 1 && removed.front() == VoxelKey(-1, 0, 0));
    GENZ_CHECK(map.size() == 1 && map.begin()->second == right);
    removePointsFarFromLocation(Vec3(10., 0., 0.), map, .5);
    GENZ_CHECK(map.empty());
}

int main() {
    exactCovariance();
    detachAtFreeze();
    frozenNonplanarLeaf();
    sharedSettingsAndPruning();
    frozenPlaneKeepsMatches(false);
    frozenPlaneKeepsMatches(true);
    subdivideAndPrune();
    std::puts("memory storage: frozen matches, lazy planes, shared thresholds and pruning passed");
}
