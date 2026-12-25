#pragma once
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>

namespace quad {
using Clock = std::chrono::steady_clock;
using Ns = std::chrono::nanoseconds;
constexpr Ns Period{125000};
inline double us(Clock::duration d) {
    return std::chrono::duration<double, std::micro>(d).count();
}

// Summarize on fixed storage, no allocation, CPU-frequency estimate or tick skipping.
struct Timing {
    struct Window {
        double work, foc, period, p99work, maxwork, maxperiod, overruns, rtf;
    } published{};
    Clock::time_point start{}, prev{};
    std::array<unsigned, 1001> hist{};
    unsigned steps = 0, gaps = 0;
    Window acc{};

    void begin() {
        start = Clock::now();
        if (prev != Clock::time_point{}) {
            const auto gap = us(start - prev);
            acc.maxperiod = std::max(acc.maxperiod, gap);
            acc.period += gap;
            ++gaps;
        }
        prev = start;
    }
    void motor(Clock::time_point t) { acc.foc += us(Clock::now() - t); }
    void end() {
        auto now = Clock::now();
        double work = us(now - start);
        acc.work += work;
        if (work > 125.) acc.overruns++;
        ++hist[static_cast<unsigned>(std::min(1000., std::ceil(work)))];
        acc.maxwork = std::max(acc.maxwork, work);
        if (++steps < 8000) return;
        unsigned count = 0;
        for (unsigned i = 0; i < hist.size(); ++i) {
            count += hist[i];
            if (count >= 7920) {
                acc.p99work = i;
                break;
            }
        }
        acc.period /= gaps;
        gaps = 0;
        acc.work /= steps;
        acc.foc /= steps;
        acc.rtf = 125. / acc.period;
        published = acc;
        steps = 0;
        hist.fill(0);
        acc = {};
    }
};
}
