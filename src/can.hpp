#pragma once

#include "vehicleio.hpp"

#include <array>
#include <cstdint>
#include <filesystem>
#include <map>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace vehicle_interface::can {

struct Frame {
    using Data = std::array<std::uint8_t, 64>;
    std::uint32_t id;
    bool extended;
    unsigned size;
    Data data;
    bool fd = false;
};

using MultiplexRange = std::pair<std::uint64_t, std::uint64_t>;

struct Signal {
    unsigned start;
    unsigned width;
    bool little_endian;
    bool signed_value;
    double scale;
    double offset;
    double minimum;
    double maximum;
    std::string multiplex;
    int floating_point = 0;
    std::string multiplex_selector{};
    std::vector<MultiplexRange> multiplex_ranges{};
};

struct Message {
    std::uint32_t id;
    bool extended;
    unsigned size;
    std::map<std::string, Signal> signals;
    bool fd = false;
};

using Database = std::map<std::string, Message>;

struct Mapping {
    std::string feedback_message;
    std::string speed_signal;
    std::string wheel_angle_signal;
    std::string command_message{};
    std::string acceleration_signal{};
    std::string wheel_angle_request_signal{};
    std::string request_counter{};
    std::string feedback_counter{};
};

struct Selection {
    Signal signal;
    std::vector<std::pair<Signal, std::vector<MultiplexRange>>> selectors;
};

struct FeedbackLayout {
    std::uint32_t id;
    bool extended;
    unsigned size;
    Selection speed;
    Selection angle;
    std::optional<Selection> counter;
    bool fd = false;
};

struct BenchLayout {
    FeedbackLayout feedback;
    std::uint32_t command_id;
    bool extended;
    unsigned size;
    Signal acceleration;
    Signal angle;
    Signal counter;
};

Mapping load_mapping(const std::filesystem::path& path);
Database load_dbc(const std::filesystem::path& path);
FeedbackLayout make_feedback_layout(const Database& dbc, const Mapping& mapping);
BenchLayout make_bench_layout(const Database& dbc, const Mapping& mapping);
std::optional<VehicleState> decode_feedback(const FeedbackLayout& layout, const Frame& frame, double time_s,
                                            std::optional<std::uint8_t> counter = std::nullopt);
Frame encode_bench_request(const BenchLayout& layout, VehicleCommand command, std::uint8_t counter);

}  // namespace vehicle_interface::can
