#pragma once
#include <cstdint>

namespace quad {
// Local x86-64, little endian; mirrored by Telemetry in dashboard.py.
// One datagram stays below typical MTU. None of these fields drive the solver.
constexpr uint64_t WireTag = 0x464f4353494d3301ULL;
struct RotorSample {
    double cmd, rpm, u, v, w, rmsU, rmsV, rmsW, current, voltage, state;
    double thrust, torque, peakLoad, peakResisted, spin, visualAngle, peakPhase;
};
struct Frame {
    uint64_t tag = WireTag, tick = 0;
    double x, y, z, qw, qx, qy, qz, vx, vy, vz, wx, wy, wz, ax, ay, az;
    double windX, windY, windZ, pack;
    double work, foc, period, p99, maxWork, maxPeriod, overruns, rtf;
    double rcGap, connected, throttle, arm, mode, rxHz, stale, lostImu, missedLogs;
    double faultMask, faultEver, sendErrors;
    RotorSample motors[4];
};
static_assert(sizeof(Frame) == 16 + (40 + 4*18) * 8);
}
