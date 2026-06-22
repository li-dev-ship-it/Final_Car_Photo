#ifndef __TCPCLIENT_HPP__
#define __TCPCLIENT_HPP__

// C++标准库
#include <string>
#include <iostream>
#include <cstdarg>
#include <cstdio>

// Linux socket 头文件
#include <sys/socket.h>
#include <netinet/in.h>
#include <arpa/inet.h>
#include <unistd.h>
#include <sys/types.h>
#include <errno.h>

class TCPClient {
private:
    int sockfd;
    struct sockaddr_in server_addr;

public:
    TCPClient();
    ~TCPClient();

    bool connect(const std::string& ip, int port);
    int sendData(const std::string& data);
    int sendFormattedData(const char* format, ...);
    bool reconnect(const std::string& ip, int port);
    bool receiveLine(std::string& line, int timeout_ms = 10);
    bool echoTest(int timeout_ms = 100);
    void echoTestLoop();
};

#endif