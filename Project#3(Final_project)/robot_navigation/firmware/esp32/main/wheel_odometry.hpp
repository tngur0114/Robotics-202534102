#pragma once

#include <cmath>
#include <cstdint>

namespace item5 {

struct WheelOdometry {
    double x = 0, y = 0, yaw = 0, v = 0, w = 0;
    int64_t stamp = 0;
    uint32_t left = 0, right = 0;

    // Subtract modulo 2^32 before interpreting the signed increment.
    static int64_t delta(uint32_t a, uint32_t b)
    {
        const uint32_t d = a - b;
        return d <= INT32_MAX ? static_cast<int64_t>(d) : static_cast<int64_t>(d) - 4294967296LL;
    }

    bool update(uint32_t l, uint32_t r, int64_t us, double radius, double track,
                int counts_per_turn, int rate_limit)
    {
        if (radius <= 0 || track <= 0 || counts_per_turn <= 0 || rate_limit <= 0 || us <= stamp) {
            return false;
        }
        const double dt = (us - stamp) * 1e-6;
        const auto dl = delta(l, left);
        const auto dr = delta(r, right);
        const bool first = stamp == 0;
        left = l;
        right = r;
        stamp = us;
        v = w = 0.0;
        if (first) return true;
        if (std::abs(dl) > rate_limit * dt + 1 || std::abs(dr) > rate_limit * dt + 1) {
            return false;
        }
        constexpr double tau = 6.283185307179586;
        const double metres_per_count = tau * radius / counts_per_turn;
        const double ds = (dl + dr) * metres_per_count / 2;
        const double da = (dr - dl) * metres_per_count / track;
        x += ds * std::cos(yaw + da / 2);
        y += ds * std::sin(yaw + da / 2);
        yaw = std::remainder(yaw + da, tau);
        v = ds / dt;
        w = da / dt;
        return true;
    }
};

}  // namespace item5
