#include "lidar_scan.hpp"

#include <array>
#include <cassert>
#include <cmath>
#include <cstdint>

namespace {

using Packet = std::array<uint8_t, item5::PACKET_BYTES>;

void write_uint16(Packet &packet, std::size_t offset, uint16_t value)
{
    packet[offset] = value & 0xff;
    packet[offset + 1] = value >> 8;
}

uint8_t fixture_crc(const Packet &packet)
{
    // Bitwise polynomial division with generator x^8 + x^6 + x^3 + x^2 + 1.
    uint16_t remainder = 0;
    for (std::size_t index = 0; index < packet.size() - 1; ++index) {
        remainder ^= static_cast<uint16_t>(packet[index]) << 8;
        for (int bit = 0; bit < 8; ++bit) {
            if (remainder & 0x8000) {
                remainder ^= 0xa680;  // 0x14d aligned to the top nine bits.
            }
            remainder <<= 1;
        }
    }
    return remainder >> 8;
}

Packet wire_packet(int start)
{
    Packet packet{};
    packet[0] = 0x54;
    packet[1] = 0x2c;
    write_uint16(packet, 2, 3600);
    write_uint16(packet, 4, static_cast<uint16_t>(start * 100));
    write_uint16(packet, 42, static_cast<uint16_t>((start + 11) % 360 * 100));
    for (int i = 0; i < 12; ++i) {
        const int angle = (start + i) % 360;
        write_uint16(packet, 6 + 3 * i, static_cast<uint16_t>(angle == 32 ? 0 : 1000 + angle));
    }
    packet.back() = fixture_crc(packet);
    return packet;
}

int feed_sweeps(item5::ScanAssembler &assembler, item5::Scan &scan, bool skip_sector)
{
    int sweeps = 0;
    for (int angle = 0; angle <= 24 + 2 * 360; angle += 12) {
        const int start = angle % 360;
        if (skip_sector && (start == 120 || start == 132)) {
            continue;
        }
        const Packet frame = wire_packet(start);
        assert(item5::valid_packet(frame.data()));
        const int64_t receipt_us = 100000 + (angle + 11) * 1000000LL / 3600;
        sweeps += assembler.add_packet(frame.data(), receipt_us, scan);
    }
    return sweeps;
}

}  // namespace

int main()
{
    // 정상 패킷의 거리 한 비트를 바꿔 CRC로 손상을 검출하는지 확인한다.
    Packet corrupt = wire_packet(348);
    assert(item5::valid_packet(corrupt.data()));
    corrupt[6] ^= 0x01;
    assert(!item5::valid_packet(corrupt.data()));

    item5::ScanAssembler assembler(80, 6000);
    item5::Scan scan;
    assert(feed_sweeps(assembler, scan, false) == 1);
    assert(std::abs(scan.scan_time - 0.1f) < 0.001f);
    assert(scan.first_ray_us > 299000 && scan.first_ray_us < 300000);
    assert(std::abs(scan.ranges[359] - 1.0f) < 0.001f);
    assert(std::abs(scan.ranges[359 - 90] - 1.09f) < 0.001f);
    assert(std::isnan(scan.ranges[359 - 32]));

    assembler.reset();
    assert(feed_sweeps(assembler, scan, true) == 0);
}
