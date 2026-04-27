#include "modernrobotics/SerialPort.hpp"
#include <fcntl.h>    // open()
#include <unistd.h>   // close(), write(), read()
#include <termios.h>  // serial port configuration
#include <stdexcept>
#include <cstring>
SerialPort::SerialPort(const std::string& port, int baud) {
    // Open file descriptor
    fd_ = open(port.c_str(), O_RDWR | O_NOCTTY);
    if(fd_ < 0) throw std::runtime_error("Failed to open " + port);
    
    // Configure serial settings
    struct termios options;
    tcgetattr(fd_, &options);           // get current settings
    cfsetispeed(&options, B115200);     // input baud
    cfsetospeed(&options, B115200);     // output baud
    options.c_cflag |= (CLOCAL | CREAD); // ain't got modem
    options.c_cflag &= ~PARENB;        // no parity
    options.c_cflag &= ~CSTOPB;        // 1 stop bit
    options.c_cflag &= ~CSIZE;
    options.c_cflag |= CS8;            // 8 bits
    options.c_cc[VMIN]  = 0;    // minimum bytes to return
    options.c_cc[VTIME] = 10;   // timeout in deciseconds (1 second)
    tcsetattr(fd_, TCSANOW, &options); // apply settings immediately
    (void)baud;
};
SerialPort::SerialPort(SerialPort&& other) noexcept : fd_(other.fd_){
    other.fd_ = -1;
}

SerialPort& SerialPort::operator=(SerialPort&& other) noexcept {

    if (this != &other){
        if (fd_ >= 0) close(fd_);
        fd_ = other.fd_;
        other.fd_ = -1;
    }

    return *this;
} 

SerialPort::~SerialPort() {
    if(fd_ >= 0) close(fd_);
};

void SerialPort::send(const std::string& cmd) {
    write(fd_, cmd.c_str(), cmd.size());
    tcdrain(fd_);  // wait until all data sent

}

std::string SerialPort::receive() {
    usleep(100000);  // 100ms wait
    char buf[256];
    memset(buf, 0, sizeof(buf));
    int n = read(fd_, buf, sizeof(buf));
    if(n > 0) return std::string(buf, n);
    return "nothing received";
}