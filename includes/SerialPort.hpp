#pragma once
#include <string>


class SerialPort {

public: 
    SerialPort(const std::string& port, int baud);
    ~SerialPort();


    void send(const std::string& cmd);
    std::string receive();

    // delete only one owner
    SerialPort(const SerialPort&) = delete;
    SerialPort& operator= (const SerialPort&)= delete;

    // Allow move
    SerialPort(SerialPort&&);

private:
    int fd_; //file descriptor
    std::string port_;
};