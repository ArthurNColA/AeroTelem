#include "serial_port.hpp"
#include <fcntl.h>   // File control: open(), O_RDWR, O_NOCTTY
#include <unistd.h>  // UNIX Standard: write(), read(), close()
#include <termios.h> // Terminal I/O settings

namespace aerotelem {

SerialPort::SerialPort(const std::string& device_path){
    device_path_ = device_path;
    file_desc_ = -1;
}

SerialPort::~SerialPort(){
    close_port();
}

bool SerialPort::open_port(){
    if (is_open()) close_port();

    file_desc_ = open(device_path_.c_str(), O_RDWR | O_NOCTTY);
    if(file_desc_ < 0 ) return false;

    struct termios tty;
    if (tcgetattr(file_desc_, &tty) != 0) {
        close_port();
        return false;
    }

    cfmakeraw(&tty);                  // Raw binary mode (no character translation)
    cfsetispeed(&tty, B115200);       // Input baud rate: 115200
    cfsetospeed(&tty, B115200);       // Output baud rate: 115200
    tty.c_cflag |= (CLOCAL | CREAD);  // Ignore modem control lines and enable receiver
    tty.c_cflag &= ~PARENB;           // No parity ("N")
    tty.c_cflag &= ~CSTOPB;           // 1 stop bit ("1")
    tty.c_cflag &= ~CSIZE;            // Clear character size mask
    tty.c_cflag |= CS8;               // 8 data bits ("8" -> 8N1)

    // Configure read() timeout (prevents indefinite blocking)
    tty.c_cc[VMIN]  = 0;              // Return immediately when data arrives or on timeout
    tty.c_cc[VTIME] = 2;              // Timeout in deciseconds: 2 = 200 ms
    if (tcsetattr(file_desc_, TCSANOW, &tty) != 0) {
        close_port();
        return false;
    }
    tcflush(file_desc_, TCIOFLUSH);   // Flush any stale I/O buffer data
    return true;
}

void SerialPort::close_port(){
    if(file_desc_ >= 0){
        close(file_desc_);
        file_desc_ = -1;
    }
}

bool SerialPort::is_open() const{
    if(file_desc_ >= 0){
        return true;
    }
    else{
        return false;
    }
}

ssize_t SerialPort::write_bytes(const uint8_t* data, size_t length){
    if(!is_open()){
        return -1;
    }
    else{
        return(write(file_desc_, data, length));
    }
}

ssize_t SerialPort::read_bytes(uint8_t* buffer, size_t max_length){
    if(!is_open()){
        return -1;
    }
    else{
        return(read(file_desc_, buffer, max_length));
    }
}

} // namespace aerotelem