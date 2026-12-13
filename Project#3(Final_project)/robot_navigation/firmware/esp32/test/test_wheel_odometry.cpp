#include "wheel_odometry.hpp"
#include <cassert>
#include <cmath>

int main() {
    using item5::WheelOdometry;
    WheelOdometry pose;
    // Synthetic fixture: one metre per wheel revolution, 1000 ticks.
    const double radius = 1.0 / 6.283185307179586;
    auto step = [&](uint32_t l, uint32_t r, int64_t us) {
        return pose.update(l, r, us, radius, 0.5, 1000, 2000);
    };
    assert(!pose.update(0, 0, 1, 0, 0.5, 1000, 2000));
    assert(step(2000, 2000, 1));
    assert(pose.x == 0 && pose.v == 0);
    assert(step(2100, 2100, 100001));
    assert(std::abs(pose.x - 0.1) < 1e-9 && std::abs(pose.v - 1.0) < 1e-9);
    assert(!step(2100, 2100, 100001));
    assert(step(2000, 2000, 200001));
    assert(std::abs(pose.x) < 1e-9 && pose.v < 0);
    assert(step(1900, 2100, 300001));
    assert(std::abs(pose.yaw - 0.4) < 1e-9 && std::abs(pose.w - 4.0) < 1e-9);
    assert(step(1900, 2200, 400001));
    assert(std::abs(pose.x - 0.05 * std::cos(0.5)) < 1e-9);
    assert(std::abs(pose.y - 0.05 * std::sin(0.5)) < 1e-9);
    assert(!step(9000, 2200, 500001));
    assert(step(9000, 2200, 600001) && pose.v == 0);
    assert(WheelOdometry::delta(2, UINT32_MAX) == 3);
    assert(WheelOdometry::delta(UINT32_MAX, 2) == -3);
}
