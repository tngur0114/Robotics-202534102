#include "lidar_scan.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace item5 {
namespace {

constexpr int POINTS_PER_PACKET = 12;
constexpr int64_t MAX_SWEEP_US = 300000;
// Conservative commissioning thresholds. Verify the angular coverage on the robot.
constexpr std::size_t MIN_RECEIVED_BINS = 270;
constexpr std::size_t MIN_VALID_BINS = 60;
constexpr std::size_t SECTOR_BINS = 30;
constexpr int MIN_RECEIVED_PER_SECTOR = 12;

uint16_t read_uint16(const uint8_t *value)
{
    return value[0] | (static_cast<uint16_t>(value[1]) << 8);
}

}  // namespace

bool valid_packet(const uint8_t *packet)
{
    if (packet[0] != 0x54 || packet[1] != 0x2c) {
        return false;
    }
    uint8_t crc = 0;
    for (std::size_t i = 0; i < PACKET_BYTES - 1; ++i) {
        crc ^= packet[i];
        for (int bit = 0; bit < 8; ++bit) {
            crc = static_cast<uint8_t>((crc << 1) ^ ((crc & 0x80) ? 0x4d : 0));
        }
    }
    return crc == packet[PACKET_BYTES - 1];
}

ScanAssembler::ScanAssembler(uint16_t min_mm, uint16_t max_mm)
: min_mm_(min_mm), max_mm_(max_mm)
{
    reset();
}

void ScanAssembler::start_sweep(int64_t start_us)
{
    ranges_.fill(std::numeric_limits<float>::quiet_NaN());
    received_.fill(false);
    received_bins_ = valid_bins_ = 0;
    start_us_ = start_us;
}

void ScanAssembler::reset()
{
    last_angle_ = -1.0f;
    start_sweep(0);
}

void ScanAssembler::add_point(float angle, uint16_t distance_mm)
{
    // Clockwise packet angles become ROS angles from -359 degrees to zero.
    const auto raw_bin = std::min(359, static_cast<int>(std::lround(angle)));
    // 센서의 시계 방향 각도를 반시계 방향으로 맞춘다. 0°는 배열의 마지막 원소, 90°는 269번이다.
    const std::size_t ros_bin = SCAN_BINS - 1 - raw_bin;
    if (!received_[ros_bin]) {
        received_[ros_bin] = true;
        ++received_bins_;
    }
    if (distance_mm < min_mm_ || distance_mm > max_mm_) {
        return;
    }
    const float distance_m = distance_mm / 1000.0f;
    if (std::isnan(ranges_[ros_bin])) {
        ++valid_bins_;
        ranges_[ros_bin] = distance_m;
    } else {
        ranges_[ros_bin] = std::min(ranges_[ros_bin], distance_m);
    }
}

bool ScanAssembler::coverage_is_sufficient() const
{
    // 패킷을 받은 각도 수와 유효 거리 수를 구분한다. 한 구간이 통째로 빠지면 전체 개수가 많아도 제외한다.
    if (received_bins_ < MIN_RECEIVED_BINS || valid_bins_ < MIN_VALID_BINS) {
        return false;
    }
    for (auto sector = received_.begin(); sector != received_.end(); sector += SECTOR_BINS) {
        if (std::count(sector, sector + SECTOR_BINS, true) < MIN_RECEIVED_PER_SECTOR) {
            return false;
        }
    }
    return true;
}

bool ScanAssembler::add_packet(const uint8_t *packet, int64_t receipt_us, Scan &complete)
{
    if (!valid_packet(packet)) {
        return false;
    }
    const auto speed = read_uint16(packet + 2);  // Degrees per second.
    const float start = read_uint16(packet + 4) / 100.0f;
    const float end = read_uint16(packet + 42) / 100.0f;
    const float span = end < start ? end + 360.0f - start : end - start;
    if (speed == 0 || start >= 360.0f || end >= 360.0f || span <= 0.0f || span > 45.0f) {
        return false;
    }

    bool completed = false;
    for (int i = 0; i < POINTS_PER_PACKET; ++i) {
        // 한 프레임에 시작점과 끝점을 포함한 12개 측정점이 들어 있어 각도 간격은 11개다.
        const float offset = span * i / (POINTS_PER_PACKET - 1);
        float angle = start + offset;
        if (angle >= 360.0f) {
            angle -= 360.0f;
        }
        // Approximate the sample time from UART receipt of the packet end and its angular speed.
        const int64_t ray_us = receipt_us - static_cast<int64_t>((span - offset) * 1e6f / speed);
        if (angle < last_angle_) {
            if (last_angle_ >= 300.0f && angle < 60.0f) {
                const int64_t boundary_us = ray_us - static_cast<int64_t>(angle * 1e6f / speed);
                const int64_t duration = boundary_us - start_us_;
                if (start_us_ > 0 && duration > 0 && duration <= MAX_SWEEP_US &&
                    coverage_is_sufficient()) {
                    complete.ranges = ranges_;
                    complete.scan_time = duration / 1e6f;
                    complete.first_ray_us = boundary_us - duration / static_cast<int64_t>(SCAN_BINS);
                    completed = true;
                }
                start_sweep(boundary_us);
            } else if (last_angle_ - angle < 2.0f) {
                continue;  // Ignore a small overlap between adjacent packets.
            } else {
                start_sweep(0);
            }
        }
        last_angle_ = angle;
        if (start_us_ > 0) {
            add_point(angle, read_uint16(packet + 6 + i * 3));
        }
    }
    return completed;
}

}  // namespace item5
