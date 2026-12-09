#include "msp.hpp"

namespace aerotelem{

void build_msp_request(uint8_t cmd_id, uint8_t* buffer) {
    buffer[0] = '$';    // 0x24
    buffer[1] = 'M';    // 0x4D
    buffer[2] = '<';    // 0x3C (PC -> Flight Controller)
    buffer[3] = 0;      // Payload size
    buffer[4] = cmd_id;
    buffer[5] = buffer[3] ^ buffer[4]; // Checksum XOR
}

bool decode_msp_attitude(const uint8_t* buffer, MSP_Attitude& out_attitude) {
    if (buffer[0] != '$' || buffer[1] != 'M' || buffer[2] != '>' ||
        buffer[3] != 6 || buffer[4] != MSP_CMD_ATTITUDE) {
        return false;
    }

    uint8_t checksum = 0;
    for (int i = 3; i <= 10; ++i) {
        checksum ^= buffer[i];
    }
    if (buffer[11] != checksum) {
        return false;
    }

    out_attitude.msp_roll = static_cast<int16_t>((static_cast<uint16_t>(buffer[6]) << 8) | buffer[5]);
    out_attitude.msp_pitch = static_cast<int16_t>((static_cast<uint16_t>(buffer[8]) << 8) | buffer[7]);
    out_attitude.msp_yaw = static_cast<int16_t>((static_cast<uint16_t>(buffer[10]) << 8) | buffer[9]);

    return true;
}

} // namespace aerotelem

