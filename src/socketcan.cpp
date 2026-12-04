#include "vehicle_socketcan.hpp"
#include "can_socket.hpp"
#include "validation.hpp"

#include <algorithm>
#include <cerrno>
#include <cstring>
#include <linux/can.h>
#include <linux/can/raw.h>
#include <linux/rtnetlink.h>
#include <net/if.h>
#include <poll.h>
#include <stdexcept>
#include <system_error>
#include <sys/socket.h>
#include <unistd.h>

namespace vehicle_interface::can {
namespace {

[[noreturn]] void sys_error(const char* what)
{
    throw std::system_error(errno, std::generic_category(), what);
}

class FileDescriptor {
public:
    explicit FileDescriptor(int fd) : fd_(fd)
    {
        if (fd < 0) {
            sys_error("open socket");
        }
    }

    ~FileDescriptor()
    {
        if (fd_ >= 0) {
            close(fd_);
        }
    }

    FileDescriptor(const FileDescriptor&) = delete;
    FileDescriptor& operator=(const FileDescriptor&) = delete;

    int get() const { return fd_; }

    int release()
    {
        const auto fd = fd_;
        fd_ = -1;
        return fd;
    }

private:
    int fd_;
};

bool link_is_vcan(unsigned index)
{
    const FileDescriptor descriptor(socket(AF_NETLINK, SOCK_RAW | SOCK_CLOEXEC, NETLINK_ROUTE));
    const sockaddr_nl target{AF_NETLINK, 0, 0, 0};
    if (connect(descriptor.get(), reinterpret_cast<const sockaddr*>(&target), sizeof(target)) < 0) {
        sys_error("connect route Netlink socket");
    }
    struct {
        nlmsghdr header;
        ifinfomsg link;
    } request{};
    request.header.nlmsg_len = NLMSG_LENGTH(sizeof(ifinfomsg));
    request.header.nlmsg_type = RTM_GETLINK;
    request.header.nlmsg_flags = NLM_F_REQUEST;
    request.header.nlmsg_seq = 1;
    request.link.ifi_family = AF_UNSPEC;
    request.link.ifi_index = static_cast<int>(index);
    if (::send(descriptor.get(), &request, request.header.nlmsg_len, 0) < 0) {
        sys_error("query CAN interface type");
    }

    alignas(nlmsghdr) unsigned char buffer[8192];
    const auto received = recv(descriptor.get(), buffer, sizeof(buffer), 0);
    if (received < 0) {
        sys_error("read CAN interface type");
    }
    int length = static_cast<int>(received);
    for (auto* msg = reinterpret_cast<nlmsghdr*>(buffer); NLMSG_OK(msg, length); msg = NLMSG_NEXT(msg, length)) {
        if (msg->nlmsg_seq != 1 || msg->nlmsg_type != RTM_NEWLINK ||
            msg->nlmsg_len < NLMSG_LENGTH(sizeof(ifinfomsg))) {
            continue;
        }
        auto* link = static_cast<ifinfomsg*>(NLMSG_DATA(msg));
        if (link->ifi_index != request.link.ifi_index) {
            continue;
        }
        int attrs = IFLA_PAYLOAD(msg);
        for (auto* attr = IFLA_RTA(link); RTA_OK(attr, attrs); attr = RTA_NEXT(attr, attrs)) {
            if ((attr->rta_type & NLA_TYPE_MASK) != IFLA_LINKINFO) {
                continue;
            }
            int info_length = RTA_PAYLOAD(attr);
            for (auto* info = static_cast<rtattr*>(RTA_DATA(attr)); RTA_OK(info, info_length);
                 info = RTA_NEXT(info, info_length)) {
                if ((info->rta_type & NLA_TYPE_MASK) == IFLA_INFO_KIND && RTA_PAYLOAD(info) == sizeof("vcan")) {
                    return std::memcmp(RTA_DATA(info), "vcan", sizeof("vcan")) == 0;
                }
            }
        }
    }
    return false;
}

bool wait_for(int fd, short events, Clock::time_point deadline)
{
    while (Clock::now() < deadline) {
        const auto remaining = std::chrono::ceil<std::chrono::milliseconds>(deadline - Clock::now()).count();
        const auto timeout = std::max<int>(0, static_cast<int>(remaining));
        pollfd descriptor{fd, events, 0};
        const int available = poll(&descriptor, 1, timeout);
        if (available > 0) {
            if ((descriptor.revents & events) != 0) {
                return true;
            }
            throw std::runtime_error("SocketCAN interface unavailable");
        }
        if (available < 0 && errno != EINTR) {
            sys_error("poll SocketCAN");
        }
    }
    return false;
}

}  // namespace

Socket::Socket(const std::string& channel, std::uint32_t id, bool extended, bool allow_vcan_transmit,
               bool receive_fd)
    : fd_(-1), allow_vcan_transmit_(allow_vcan_transmit)
{
    const auto index = if_nametoindex(channel.c_str());
    if (!index) {
        sys_error("find SocketCAN interface");
    }
    if (allow_vcan_transmit && !link_is_vcan(index)) {
        throw std::invalid_argument("bench transmission requires a Linux vcan interface");
    }
    // Bind to a specific ifindex and check it again after binding. A removed link
    // invalidates the socket's binding; data is sent without a destination address.
    FileDescriptor descriptor(socket(PF_CAN, SOCK_RAW | SOCK_CLOEXEC | SOCK_NONBLOCK, CAN_RAW));
    const can_filter filter{id | (extended ? CAN_EFF_FLAG : 0),
                            (extended ? CAN_EFF_MASK : CAN_SFF_MASK) | CAN_EFF_FLAG | CAN_RTR_FLAG};
    if (setsockopt(descriptor.get(), SOL_CAN_RAW, CAN_RAW_FILTER, &filter, sizeof(filter)) < 0) {
        sys_error("filter SocketCAN feedback");
    }
    if (receive_fd) {
        const int enabled = 1;
        if (setsockopt(descriptor.get(), SOL_CAN_RAW, CAN_RAW_FD_FRAMES, &enabled, sizeof(enabled)) < 0) {
            sys_error("enable SocketCAN FD reception");
        }
    }
    sockaddr_can address{};
    address.can_family = AF_CAN;
    address.can_ifindex = static_cast<int>(index);
    if (bind(descriptor.get(), reinterpret_cast<const sockaddr*>(&address), sizeof(address)) < 0) {
        sys_error("bind SocketCAN");
    }
    if (allow_vcan_transmit && !link_is_vcan(index)) {
        throw std::invalid_argument("bench transmission requires a Linux vcan interface");
    }
    fd_ = descriptor.release();
}

Socket::~Socket()
{
    close(fd_);
}

std::optional<Frame> Socket::receive(Clock::time_point deadline)
{
    while (wait_for(fd_, POLLIN, deadline)) {
        canfd_frame input{};
        const auto size = recv(fd_, &input, sizeof(input), 0);
        if (size < 0) {
            if (errno == EAGAIN || errno == EINTR) {
                continue;
            }
            sys_error("read SocketCAN feedback");
        }
        const bool fd = size == CANFD_MTU;
        if ((!fd && size != CAN_MTU) || input.len > (fd ? CANFD_MAX_DLEN : CAN_MAX_DLEN) ||
            (input.can_id & (CAN_ERR_FLAG | CAN_RTR_FLAG)) != 0) {
            continue;
        }
        const bool extended = (input.can_id & CAN_EFF_FLAG) != 0;
        Frame frame{input.can_id & (extended ? CAN_EFF_MASK : CAN_SFF_MASK), extended, input.len, {}, fd};
        std::copy_n(input.data, input.len, frame.data.begin());
        return frame;
    }
    return std::nullopt;
}

void Socket::send(const Frame& frame, Clock::time_point deadline)
{
    if (!allow_vcan_transmit_) {
        throw std::logic_error("CAN backend is open for feedback only");
    }
    if (frame.fd || frame.size > CAN_MAX_DLEN || frame.id > (frame.extended ? CAN_EFF_MASK : CAN_SFF_MASK)) {
        throw std::invalid_argument("invalid synthetic CAN frame");
    }
    can_frame output{};
    output.can_id = frame.id | (frame.extended ? CAN_EFF_FLAG : 0);
    output.len = static_cast<decltype(output.len)>(frame.size);
    std::copy_n(frame.data.begin(), frame.size, output.data);
    while (wait_for(fd_, POLLOUT, deadline)) {
        const auto result = ::send(fd_, &output, sizeof(output), 0);
        if (result == CAN_MTU) {
            return;
        }
        if (result < 0 && (errno == EAGAIN || errno == EINTR)) {
            continue;
        }
        if (result < 0) {
            sys_error("send synthetic vcan frame");
        }
        throw std::runtime_error("incomplete synthetic vcan frame write");
    }
    throw std::runtime_error("synthetic vcan frame send timed out");
}

}  // namespace vehicle_interface::can

namespace vehicle_interface {
namespace {

std::chrono::milliseconds validate_timeout(std::chrono::milliseconds timeout)
{
    if (timeout.count() <= 0 || timeout > std::chrono::seconds(10)) {
        throw std::invalid_argument("CAN timeout must be in (0, 10] seconds");
    }
    return timeout;
}

VehicleState read_feedback(can::Socket& socket, const can::FeedbackLayout& layout, can::Clock::time_point start,
                           can::Clock::time_point deadline, std::optional<std::uint8_t> counter = std::nullopt)
{
    while (const auto frame = socket.receive(deadline)) {
        const double elapsed = std::chrono::duration<double>(can::Clock::now() - start).count();
        if (auto state = can::decode_feedback(layout, *frame, elapsed, counter)) {
            return *state;
        }
    }
    throw std::runtime_error("no valid matching CAN feedback before deadline");
}

}  // namespace

struct CanMonitor::Impl {
    can::FeedbackLayout layout;
    can::Socket socket;
    can::Clock::time_point start = can::Clock::now();
    std::chrono::milliseconds timeout;
};

CanMonitor::CanMonitor(const std::string& channel, const std::filesystem::path& dbc,
                       const std::filesystem::path& mapping, std::chrono::milliseconds timeout)
{
    timeout = validate_timeout(timeout);
    auto layout = can::make_feedback_layout(can::load_dbc(dbc), can::load_mapping(mapping));
    impl_.reset(new Impl{layout, {channel, layout.id, layout.extended, false, layout.fd},
                         can::Clock::now(), timeout});
}

CanMonitor::~CanMonitor() = default;

VehicleState CanMonitor::read_state()
{
    return read_feedback(impl_->socket, impl_->layout, impl_->start, can::Clock::now() + impl_->timeout);
}

struct VcanBench::Impl {
    can::BenchLayout layout;
    can::Socket socket;
    can::Clock::time_point start;
    std::chrono::milliseconds timeout;
    std::uint8_t counter = 0;
};

VcanBench::VcanBench(const std::string& channel, const std::filesystem::path& dbc,
                     const std::filesystem::path& mapping, std::chrono::milliseconds timeout)
{
    timeout = validate_timeout(timeout);
    auto layout = can::make_bench_layout(can::load_dbc(dbc), can::load_mapping(mapping));
    impl_.reset(new Impl{layout, {channel, layout.feedback.id, layout.feedback.extended, true},
                         can::Clock::now(), timeout});
}

VcanBench::~VcanBench() = default;

VehicleState VcanBench::step(VehicleCommand command, double dt_s)
{
    validate_step(command, dt_s);
    const auto counter = ++impl_->counter;
    const auto frame = can::encode_bench_request(impl_->layout, command, counter);
    const auto deadline = can::Clock::now() + impl_->timeout;
    impl_->socket.send(frame, deadline);
    return read_feedback(impl_->socket, impl_->layout.feedback, impl_->start, deadline, counter);
}

}  // namespace vehicle_interface
