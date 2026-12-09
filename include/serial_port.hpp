#ifndef SERIAL_PORT_HPP 
#define SERIAL_PORT_HPP

#include <cstdint>
#include <cstddef>
#include <string>
#include<sys/types.h>

namespace aerotelem {

class SerialPort {
public: 
    explicit SerialPort(const std::string& device_path);
    ~SerialPort();
    bool open_port();
    void close_port();
    bool is_open() const;
    ssize_t write_bytes(const uint8_t* data, size_t length);
    ssize_t read_bytes(uint8_t* buffer, size_t max_length);
    
private:
    int file_desc_;
    std::string device_path_;

};

} // namespace aerotelem

#endif // SERIAL_PORT_HPP
