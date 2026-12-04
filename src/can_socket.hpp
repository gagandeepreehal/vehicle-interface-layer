#pragma once

#include "can.hpp"

#include <chrono>
#include <optional>
#include <string>

namespace vehicle_interface::can {

using Clock = std::chrono::steady_clock;

class Socket {
public:
    Socket(const std::string& channel, std::uint32_t id, bool extended, bool allow_vcan_transmit,
           bool receive_fd = false);
    ~Socket();
    Socket(const Socket&) = delete;
    Socket& operator=(const Socket&) = delete;

    std::optional<Frame> receive(Clock::time_point deadline);
    void send(const Frame& frame, Clock::time_point deadline);

private:
    int fd_;
    bool allow_vcan_transmit_;
};

}  // namespace vehicle_interface::can
