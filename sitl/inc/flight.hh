#pragma once
#include "frames.hh"
#include "logger.h"
#include "propulsion.h"
#include "rc_thread.h"
#include "timing.hh"
#include "wire.hh"
#include <arpa/inet.h>
#include <algorithm>
#include <cstring>
#include <unistd.h>
#include <sys/socket.h>
#include <immintrin.h>

namespace quad {
class Flight {
    struct Running {
        double u2, v2, w2, peak, load, resisted;
    } stats[4]{};
    double phase[4]{};
    int fd = -1;
    uint64_t last = 0, faultEver = 0, faultRecent = 0, lost = 0, rx = 0, rate = 0, errors = 0;
    bool stale = true, started = false;
    Clock::time_point deadline{};

    void sendFrame(const Frame &f, unsigned port) {
        sockaddr_in dest{};
        dest.sin_family = AF_INET;
        dest.sin_port = htons(port);
        dest.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
        if (sendto(fd, &f, sizeof(f), MSG_DONTWAIT, reinterpret_cast<sockaddr *>(&dest),
                   sizeof(dest)) != static_cast<ssize_t>(sizeof(f))) ++errors;
    }

    void accumulate(const PropulsionState &p) {
        faultEver |= p.fault_mask;
        faultRecent |= p.fault_mask;
        for (int m = 0; m < 4; ++m) {
            auto &a = stats[m];
            const auto *s = propulsion_scope(m);
            for (int k = 0; k < CYCLES_PER_STEP; ++k, s += SCOPE_COLS) {
                const double u = s[6], v = s[7], w = -u-v;
                a.u2 += u*u;
                a.v2 += v*v;
                a.w2 += w*w;
                a.peak = std::max({a.peak, std::abs(u), std::abs(v), std::abs(w)});
            }
            a.load = std::max<double>(a.load, p.load[m]);
            a.resisted = std::max<double>(a.resisted, p.resisted[m]);
            // Only the view angle is slowed, to avoid a backwards alias in the GUI.
            phase[m] += spin_sign[m] * p.omega[m] * Dt / 40.;
        }
    }

  public:
    bool start() {
        if (io_init() != 0) return false;
        fd = socket(AF_INET, SOCK_DGRAM | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
        if (fd < 0 || rc_thread_start() != 0) return false;
        started = true;
        return true;
    }

    ~Flight() {
        if (started) {
            rc_thread_stop();
            io_close();
        }
        if (fd >= 0) close(fd);
    }

    void pace() {
        auto now = Clock::now();
        // Preserve the phase across small WSL preemptions; never drop ticks.
        if (now > deadline + std::chrono::milliseconds(20)) deadline = now;
        while (now < deadline) {
            _mm_pause();
            now = Clock::now();
        }
        deadline += Period;
    }

    bool receive(uint64_t ticks, float (&command)[4]) {
        rc_set_tick(ticks);
        const int count = io_read_dshot(command);
        if (count < 0) return false;
        rx += count;
        if (count) last = ticks;
        stale = ticks - last >= 800;
        if (stale) std::fill_n(command, 4, 0.f);
        if ((ticks+1) % 8000 == 0) {
            rate = rx;
            rx = 0;
        }
        return true;
    }

    void publish(uint64_t tick, const Motion &body, const Vec &air,
                 const PropulsionState &p, const Timing::Window &w) {
        const ImuPacket imu = body.packet(tick * Dt);
        if (!io_send_imu(&imu)) ++lost;
        accumulate(p);
        if (tick % 125 != 0) return; // 64 Hz, 750 FOC samples per motor
        const auto &q = body.pose.Rot();
        const auto &pos = body.pose.Pos();
        const auto &v = body.velocity;
        const auto &omega = body.rate;
        const auto &a = body.specific;
        Frame frame{WireTag, tick,
            pos.X(), pos.Y(), pos.Z(), q.W(), q.X(), q.Y(), q.Z(), v.X(), v.Y(), v.Z(),
            omega.X(), omega.Y(), omega.Z(), a.X(), a.Y(), a.Z(),
            air.X(), air.Y(), air.Z(), p.v_bus,
            w.work, w.foc, w.period, w.p99work, w.maxwork, w.maxperiod, w.overruns, w.rtf,
            double(rc_max_gap_us()), double(rc_connected()), double(rc_channel(2)),
            double(rc_channel(4)), double(rc_channel(5)), double(rate), double(stale),
            double(lost), double(logger_missed()), double(faultRecent), double(faultEver),
            double(errors), {}};
        for (int i = 0; i < 4; ++i) {
            auto &sum = stats[i];
            frame.motors[i] = {p.dshot[i], p.rpm[i], p.phase[i][0], p.phase[i][1], p.phase[i][2],
                std::sqrt(sum.u2/750), std::sqrt(sum.v2/750), std::sqrt(sum.w2/750),
                p.idc[i], p.bus[i], double(p.state[i]), p.thrust[i], p.torque[i],
                sum.load, sum.resisted, spin_sign[i] * p.omega[i], phase[i], sum.peak};
            sum = {};
        }
        faultRecent = 0;
        sendFrame(frame, 9100);  // Jazzy dashboard and recorder
        sendFrame(frame, 9101);  // read-only 3D Gazebo viewer
    }
};
}
