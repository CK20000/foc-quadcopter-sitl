#pragma once
#include <gz/math/Pose3.hh>
#include <gz/math/Vector3.hh>
#include <cmath>
#include "io.h"

namespace quad {
using Vec = gz::math::Vector3d;
using Pose = gz::math::Pose3d;
constexpr double G = 9.80665;
constexpr double Dt = 0.000125;
static_assert(sizeof(ImuPacket) == 144 && sizeof(RcPacket) == 40);

struct Motion {
    Pose pose;       // body FLU -> east/north/up
    Vec velocity;    // ENU, m/s
    Vec rate;        // FLU, rad/s
    Vec specific;    // FLU, m/s^2 (accelerometer, not gravity alone)

    ImuPacket packet(double time) const {
        // This is the 2026.6.0-alpha 18-double ABI (see README.md), NOT current
        // upstream master. Its gyro receiver inverts Y, and acc receiver negates XYZ.
        // The quaternion receiver applies Rz(+90 deg); it reports heading
        // clockwise from north and negates its internal pitch when displaying.
        const auto &q = pose.Rot();
        const auto &p = pose.Pos();
        const double deg = 180.0 / (3.141592653589793 * 6378137.0);
        // BF mirrors GPS through the first sample. Local equatorial tangent
        // plane, origin (lon,lat)=(0,0); field order longitude then latitude.
        return {time, {rate.X(), -rate.Y(), rate.Z()},
                {-specific.X(), -specific.Y(), -specific.Z()},
                {q.W(), q.X(), -q.Y(), -q.Z()},
                {velocity.X(), velocity.Y(), velocity.Z()},
                {-p.X() * deg, -p.Y() * deg, p.Z()},
                101325.0 * std::pow(1.0 - 2.25577e-5 * p.Z(), 5.25588)};
    }
};
}
