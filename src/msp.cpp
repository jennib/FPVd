#include "msp.hpp"

#include <winsock2.h>
#include <chrono>
#include <stdexcept>
#include <vector>

namespace fpvd {
namespace {
using Clock = std::chrono::steady_clock;
using Byte = unsigned char;

// Use a single transaction deadline, including connect and partial frames.
struct Client {
    SOCKET socket = ::socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
    Clock::time_point deadline = Clock::now() + std::chrono::milliseconds(1500);

    ~Client() { if (socket != INVALID_SOCKET) closesocket(socket); }

    void wait(bool writing) const {
        const auto us = std::chrono::duration_cast<std::chrono::microseconds>(
            deadline - Clock::now()).count();
        if (us <= 0) throw std::runtime_error("MSP timeout");
        timeval tv{long(us / 1000000), long(us % 1000000)};
        fd_set ready{}, failed{};
        FD_SET(socket, &ready);
        FD_SET(socket, &failed);
        const auto rc = select(0, writing ? nullptr : &ready, writing ? &ready : nullptr,
                               &failed, &tv);
        if (rc == 0) throw std::runtime_error("MSP timeout");
        if (rc < 0 || FD_ISSET(socket, &failed)) throw std::runtime_error("No TCP connection");
    }

    void connectLocal(unsigned short port) const {
        u_long mode = 1;
        if (socket == INVALID_SOCKET || ioctlsocket(socket, FIONBIO, &mode))
            throw std::runtime_error("Socket unavailable");
        sockaddr_in address{};
        address.sin_family = AF_INET;
        address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
        address.sin_port = htons(port);
        if (connect(socket, reinterpret_cast<const sockaddr*>(&address), sizeof(address))) {
            if (WSAGetLastError() != WSAEWOULDBLOCK) throw std::runtime_error("Connect failed");
            wait(true);
        }
    }

    Byte readByte() const {
        wait(false);
        char b{};
        if (recv(socket, &b, 1, 0) != 1) throw std::runtime_error("Incomplete MSP reply");
        return static_cast<Byte>(b);
    }

    std::vector<Byte> query(Byte id, Byte expected) const {
        const Byte frame[] = {'$', 'M', '<', 0, id, id};
        for (int offset = 0; offset < 6;) {
            wait(true);
            const int n = send(socket, reinterpret_cast<const char*>(frame)+offset, 6-offset, 0);
            if (n <= 0) throw std::runtime_error("MSP write failed");
            offset += n;
        }
        if (readByte() != '$' || readByte() != 'M' || readByte() != '>')
            throw std::runtime_error("Invalid MSP reply");
        if (readByte() != expected || readByte() != id)
            throw std::runtime_error("Unexpected MSP message");
        Byte check = expected ^ id;
        std::vector<Byte> data(expected);
        for (auto& b : data) {
            b = readByte();
            check ^= b;
        }
        if (readByte() != check) throw std::runtime_error("MSP checksum mismatch");
        return data;
    }
};
}

Probe probeBetaflight(unsigned short port) {
    WSADATA wsa{};
    if (WSAStartup(MAKEWORD(2, 2), &wsa)) return {false, "Winsock unavailable"};
    struct Cleanup { ~Cleanup() { WSACleanup(); } } cleanup;
    try {
        Client client;
        client.connectLocal(port);
        const auto api = client.query(1, 3);     // MSP_API_VERSION
        const auto variant = client.query(2, 4); // MSP_FC_VARIANT
        if (std::string(variant.begin(), variant.end()) != "BTFL")
            return {false, "MSP device is not Betaflight"};
        const auto fw = client.query(3, 3);      // MSP_FC_VERSION
        return {true, "BTFL " + std::to_string(fw[0]) + "." + std::to_string(fw[1]) +
                      "." + std::to_string(fw[2]) + "   API " + std::to_string(api[1]) +
                      "." + std::to_string(api[2])};
    } catch (const std::runtime_error& e) {
        return {false, e.what()};
    }
}
}
