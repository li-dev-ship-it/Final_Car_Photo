#include "TCPClient.hpp"
#include <cstring>

TCPClient::TCPClient() : sockfd(-1)
{
}

TCPClient::~TCPClient()
{
    if (sockfd >= 0) {
        close(sockfd);
    }
}

bool TCPClient::connect(const std::string& ip, int port)
{
    sockfd = socket(AF_INET, SOCK_STREAM, 0);
    if (sockfd < 0) {
        std::cerr << "Socket creation failed" << std::endl;
        return false;
    }

    server_addr.sin_family = AF_INET;
    server_addr.sin_port = htons(port);
    if (inet_pton(AF_INET, ip.c_str(), &server_addr.sin_addr) <= 0) {
        std::cerr << "Invalid address" << std::endl;
        return false;
    }

    if (::connect(sockfd, (struct sockaddr*)&server_addr, sizeof(server_addr)) < 0) {
        std::cerr << "Connection failed" << std::endl;
        return false;
    }

    std::cout << "Connected to " << ip << ":" << port << std::endl;
    return true;
}

int TCPClient::sendData(const std::string& data)
{
    if (sockfd >= 0) {
        return send(sockfd, data.c_str(), data.length(), MSG_NOSIGNAL);
    }
    return -1;
}

int TCPClient::sendFormattedData(const char* format, ...)
{
    char buffer[512];
    va_list args;
    va_start(args, format);
    vsnprintf(buffer, sizeof(buffer), format, args);
    va_end(args);
    return sendData(std::string(buffer));
}

bool TCPClient::reconnect(const std::string& ip, int port)
{
    if (sockfd >= 0) {
        close(sockfd);
        sockfd = -1;
    }
    printf("重连中...\n");
    return connect(ip, port);
}

bool TCPClient::receiveLine(std::string& line, int timeout_ms)
{
    static std::string buffer;

    if (timeout_ms > 0) {
        struct timeval tv;
        tv.tv_sec = timeout_ms / 1000;
        tv.tv_usec = (timeout_ms % 1000) * 1000;
        setsockopt(sockfd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
    }

    char ch;
    while (true) {
        int ret = recv(sockfd, &ch, 1, 0);
        if (ret <= 0) {
            if (errno == EAGAIN || errno == EWOULDBLOCK) {
                return false;
            }
            return false;
        }

        if (ch == '\n') {
            line = buffer;
            buffer.clear();
            return true;
        } else if (ch != '\r') {
            buffer += ch;
        }
    }
}

bool TCPClient::echoTest(int timeout_ms)
{
    std::string received;

    if (receiveLine(received, timeout_ms)) {
        std::cout << "收到: " << received << std::endl;
        sendFormattedData("%s\n", received.c_str());
        std::cout << "应答: " << received << std::endl;
        return true;
    }
    return false;
}

void TCPClient::echoTestLoop()
{
    while (true) {
        echoTest(100);
        usleep(10000);
    }
}