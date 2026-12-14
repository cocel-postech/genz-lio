// This file is part of GenZ-LIO, released under the GNU GPL v2.
#pragma once

#include <Eigen/Core>

#include <cstdint>
#include <cstring>
#include <utility>

namespace genz_lio {

/// World covariances are nearly symmetric. Store six double bit patterns and
/// the three exact, signed bit-pattern differences to their mirror entries.
/// Exceptional matrices that cannot be encoded use a verbatim copy.
class StoredCovariance {
    using Word = std::uint64_t;
    using Matrix = Eigen::Matrix3d;
    static_assert(sizeof(double) == sizeof(Word));
    static constexpr Word kBias = Word{1} << 20;
    static constexpr Word kMask = 2 * kBias - 1;
    static constexpr Word kFull = Word{1} << 63;

    struct Triangle {
        Word xx, yy, zz, xy, xz, yz;
    };
    union {
        Triangle triangle_;
        Matrix *full_;
    };
    Word delta_;

    static Word bits(double value) {
        Word out;
        std::memcpy(&out, &value, sizeof(out));
        return out;
    }
    static double value(Word bits) {
        double out;
        std::memcpy(&out, &bits, sizeof(out));
        return out;
    }

public:
    explicit StoredCovariance(const Matrix &m) {
        Triangle t{bits(m(0, 0)), bits(m(1, 1)), bits(m(2, 2)),
                   bits(m(0, 1)), bits(m(0, 2)), bits(m(1, 2))};
        // Unsigned modular arithmetic covers the sign boundary without
        // signed overflow, including +0/-0, subnormals and arbitrary inputs.
        const Word xy = bits(m(1, 0)) - t.xy + kBias;
        const Word xz = bits(m(2, 0)) - t.xz + kBias;
        const Word yz = bits(m(2, 1)) - t.yz + kBias;
        if ((xy | xz | yz) <= kMask) {
            triangle_ = t;
            delta_ = xy | (xz << 21) | (yz << 42);
        } else {
            full_ = new Matrix(m);
            delta_ = kFull;
        }
    }

    StoredCovariance(const StoredCovariance &other) : delta_(other.delta_) {
        if (delta_ == kFull) full_ = new Matrix(*other.full_);
        else triangle_ = other.triangle_;
    }

    StoredCovariance(StoredCovariance &&other) noexcept : delta_(other.delta_) {
        if (delta_ == kFull) {
            full_ = other.full_;
            other.triangle_ = {};
            other.delta_ = kBias | (kBias << 21) | (kBias << 42);
        } else triangle_ = other.triangle_;
    }

    StoredCovariance &operator=(StoredCovariance other) noexcept {
        if (delta_ == kFull) delete full_;
        delta_ = other.delta_;
        if (delta_ == kFull) full_ = std::exchange(other.full_, nullptr);
        else triangle_ = other.triangle_;
        return *this;
    }

    ~StoredCovariance() {
        if (delta_ == kFull) delete full_;
    }

    Matrix matrix() const {
        if (delta_ == kFull) return *full_;
        const auto &t = triangle_;
        Matrix m;
        m(0, 0) = value(t.xx);
        m(1, 1) = value(t.yy);
        m(2, 2) = value(t.zz);
        m(0, 1) = value(t.xy);
        m(0, 2) = value(t.xz);
        m(1, 2) = value(t.yz);
        m(1, 0) = value(t.xy + (delta_ & kMask) - kBias);
        m(2, 0) = value(t.xz + ((delta_ >> 21) & kMask) - kBias);
        m(2, 1) = value(t.yz + (delta_ >> 42) - kBias);
        return m;
    }
};

}  // namespace genz_lio
