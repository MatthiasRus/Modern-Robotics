#pragma once
#include <string>


class SerialPort {
private:
    int fd_ = -1; //file descriptor
    std::string port_;

public: 
    SerialPort(const std::string& port, int baud);
    ~SerialPort();


    void send(const std::string& cmd);
    std::string receive();

    // delete only one owner
    SerialPort(const SerialPort&) = delete;
    SerialPort& operator= (const SerialPort&)= delete;

    // Allow move
    SerialPort(SerialPort&& other) noexcept;
    SerialPort& operator=(SerialPort&& other) noexcept;

};