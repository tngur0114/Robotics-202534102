#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

namespace item5 {

constexpr std::size_t SCAN_BINS = 360;
constexpr std::size_t PACKET_BYTES = 47;

struct Scan {
    std::array<float, SCAN_BINS> ranges;
    int64_t first_ray_us;  // First angle in the ROS array, at the end of a clockwise sweep.
    float scan_time;
};

bool valid_packet(const uint8_t *packet);

class ScanAssembler {
public:
    ScanAssembler(uint16_t min_mm, uint16_t max_mm);
    // CRC 검사와 회전 경계 판정을 통과해 한 바퀴가 완성될 때만 true를 반환한다.
    bool add_packet(const uint8_t *packet, int64_t receipt_us, Scan &complete);
    void reset();

private:
    bool coverage_is_sufficient() const;
    void start_sweep(int64_t start_us);
    void add_point(float angle, uint16_t distance_mm);

    uint16_t min_mm_;
    uint16_t max_mm_;
    std::array<float, SCAN_BINS> ranges_;
    std::array<bool, SCAN_BINS> received_;
    std::size_t received_bins_ = 0;
    std::size_t valid_bins_ = 0;
    int64_t start_us_ = 0;
    float last_angle_ = -1.0f;
};

}  // namespace item5
