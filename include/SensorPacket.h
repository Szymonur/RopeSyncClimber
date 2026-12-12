#pragma once
#include <stdint.h>
namespace PacketFlags {
constexpr uint8_t HX_OK=1u<<0;
constexpr uint8_t IMU_OK=1u<<1;
constexpr uint8_t BARO_OK=1u<<2;
}
constexpr uint32_t DATA_MAGIC=0x434C494D; // CLIM
constexpr uint32_t ACK_MAGIC=0x41434B31;  // ACK1
struct SensorPacket {
    uint32_t magic;
    uint32_t session;
    uint32_t timestampMs;
    uint32_t sequence;
    uint8_t flags;
    uint8_t reserved[3];
    int32_t loadRawDelta;
    float ax,ay,az,gx,gy,gz,mx,my,mz;
    float qw,qx,qy,qz; // orientacja bezwzgledna (BNO055)
    float relQw,relQx,relQy,relQz; // orientacja wzgledem START
    float pressurePa,temperatureC;
};
struct AckPacket {
    uint32_t magic;
    uint32_t session;
    uint32_t sequence;
};
static_assert(sizeof(SensorPacket)<250, "ESP-NOW payload too large");
