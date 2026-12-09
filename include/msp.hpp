#ifndef MSP_HPP 
#define MSP_HPP
#include <cstdint>
#include <cstddef>

namespace aerotelem {
constexpr uint8_t MSP_CMD_ATTITUDE = 108; // roll, pitch, yaw
constexpr size_t MSP_REQUEST_SIZE = 6;
constexpr size_t MSP_ATTITUDE_RESPONSE_SIZE = 12;

struct MSP_Attitude{
    int16_t msp_roll;
    int16_t msp_pitch;
    int16_t msp_yaw;
};

void build_msp_request(uint8_t cmd_id, uint8_t* buffer);

bool decode_msp_attitude(const uint8_t* buffer, MSP_Attitude& out_attitude);


} // namespace aerotelem

#endif // MSP_HPP