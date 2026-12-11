#include <iostream>
#include <iomanip>
#include <cmath>
#include <thread>
#include <chrono>

#include "serial_port.hpp"
#include "msp.hpp"
#include "telemetry.hpp"

using namespace aerotelem;

int main() {

    SerialPort drone_port("/dev/ttyACM0");
    MSP_Attitude drone_data;
    MovingAverageFilter drone_roll_filter(4);
    MovingAverageFilter drone_pitch_filter(4);

    uint8_t request_msp[MSP_REQUEST_SIZE];
    uint8_t response_msp[MSP_ATTITUDE_RESPONSE_SIZE];

    int16_t filtered_roll_decideg;
    int16_t filtered_pitch_decideg;

    // Open USB serial port
    if (!drone_port.open_port()) {
        std::cerr << "[ERROR] Failed to open /dev/ttyACM0" << std::endl;
        return 1;
    }

    // Build MSP_ATTITUDE request (6 bytes)
    build_msp_request(MSP_CMD_ATTITUDE, request_msp);

    // Real-time acquisition loop (20 Hz)
    while (true) {
        // Send MSP request
        drone_port.write_bytes(request_msp, MSP_REQUEST_SIZE);

        // Read MSP response (12 bytes, handling partial reads)
        size_t total_read = 0;
        while (total_read < MSP_ATTITUDE_RESPONSE_SIZE) {
            ssize_t n = drone_port.read_bytes(&response_msp[total_read], MSP_ATTITUDE_RESPONSE_SIZE - total_read);
            if (n <= 0) break;
            total_read += static_cast<size_t>(n);
        }

        // Decode MSP response
        if (total_read == MSP_ATTITUDE_RESPONSE_SIZE && decode_msp_attitude(response_msp, drone_data)) {
            // Filter Roll & Pitch (Yaw is circular 0..360 deg, kept unfiltered)
            filtered_roll_decideg = drone_roll_filter.update(drone_data.msp_roll);
            filtered_pitch_decideg = drone_pitch_filter.update(drone_data.msp_pitch);

            // Display aligned real-time attitude
            std::cout << std::fixed << std::setprecision(1)
                      << "Roll: "  << std::setw(6) << (filtered_roll_decideg / 10.0)  << " deg | "
                      << "Pitch: " << std::setw(6) << (filtered_pitch_decideg / 10.0) << " deg | "
                      << "Yaw: "   << std::setw(3) << drone_data.msp_yaw << " deg";

            if (std::abs(filtered_roll_decideg) > MAX_SAFE_ANGLE_DECIDEG ||
                std::abs(filtered_pitch_decideg) > MAX_SAFE_ANGLE_DECIDEG) {
                std::cout << "  [ALERT: CRITICAL ANGLE!]";
            }
            std::cout << std::endl;
        } else {
            std::cerr << "[WARN] Incomplete or invalid MSP frame" << std::endl;
        }

        // 50 ms period (20 Hz)
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
    return 0;
}