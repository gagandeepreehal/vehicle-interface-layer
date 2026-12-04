#include "can.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <fstream>
#include <nlohmann/json.hpp>
#include <regex>
#include <set>
#include <sstream>
#include <stdexcept>

namespace vehicle_interface::can {
namespace {

constexpr auto extended_flag = 0x80000000U;
constexpr auto extended_mask = 0x1fffffffU;
constexpr auto standard_mask = 0x7ffU;

std::ifstream open_input(const std::filesystem::path& path)
{
    std::ifstream input(path);
    if (!input) {
        throw std::runtime_error("cannot open " + path.string());
    }
    return input;
}

template <typename F>
void signal_bits(const Signal& signal, F&& apply)
{
    unsigned position = signal.start;
    for (unsigned index = 0; index < signal.width; ++index) {
        apply(position, signal.little_endian ? index : signal.width - index - 1);
        // DBC Motorola signals start at their MSB and cross between bytes in sawtooth order.
        if (signal.little_endian) {
            ++position;
        } else {
            position = (position % 8 == 0) ? position + 15 : position - 1;
        }
    }
}

std::uint64_t raw_value(const Frame& frame, const Signal& signal)
{
    std::uint64_t value = 0;
    signal_bits(signal, [&](unsigned position, unsigned index) {
        value |= std::uint64_t{(frame.data[position / 8] >> (position % 8)) & 1U} << index;
    });
    return value;
}

double physical_value(const Frame& frame, const Signal& signal)
{
    const auto raw = raw_value(frame, signal);
    double value = static_cast<double>(raw);
    if (signal.floating_point == 1) {
        const auto bits = static_cast<std::uint32_t>(raw);
        float plain;
        std::memcpy(&plain, &bits, sizeof(plain));
        value = plain;
    } else if (signal.floating_point == 2) {
        std::memcpy(&value, &raw, sizeof(value));
    } else if (signal.signed_value && (raw >> (signal.width - 1)) != 0) {
        const auto mask = std::uint64_t(-1) >> (64 - signal.width);
        value = -1.0 - static_cast<double>(mask ^ raw);
    }
    return value * signal.scale + signal.offset;
}

void set_value(Frame& frame, const Signal& signal, double value)
{
    if (!std::isfinite(value) || value < signal.minimum || value > signal.maximum) {
        throw std::invalid_argument("bench value outside its DBC range");
    }
    const auto raw = std::round((static_cast<long double>(value) - signal.offset) / signal.scale);
    const auto limit = std::ldexp(1.0L, signal.width - static_cast<unsigned>(signal.signed_value));
    const auto minimum = signal.signed_value ? -limit : 0;
    if (!std::isfinite(raw) || raw < minimum || raw >= limit) {
        throw std::invalid_argument("bench value cannot be encoded in its DBC signal");
    }
    const auto bits = raw < 0 ? static_cast<std::uint64_t>(static_cast<std::int64_t>(raw))
                              : static_cast<std::uint64_t>(raw);
    signal_bits(signal, [&](unsigned position, unsigned index) {
        frame.data[position / 8] |= ((bits >> index) & 1U) << (position % 8);
    });
}

const Message& find_message(const Database& dbc, const std::string& name)
{
    const auto found = dbc.find(name);
    if (found == dbc.end()) {
        throw std::invalid_argument("unknown DBC message " + name);
    }
    if (found->second.size < 1 || found->second.size > Frame::Data{}.size()) {
        throw std::invalid_argument("mapped DBC message has an invalid payload length");
    }
    return found->second;
}

void validate_signal(const Message& message, const Signal& signal, const std::string& name)
{
    if (signal.start >= message.size * 8 || signal.width < 1 || signal.width > 64 ||
        !std::isfinite(signal.scale) || signal.scale == 0 || !std::isfinite(signal.offset) ||
        (signal.floating_point == 1 && signal.width != 32) ||
        (signal.floating_point == 2 && signal.width != 64) || signal.floating_point > 2) {
        throw std::invalid_argument("invalid DBC signal " + name);
    }
    signal_bits(signal, [&](unsigned position, unsigned) {
        if (position >= message.size * 8) {
            throw std::invalid_argument("DBC signal " + name + " extends past its frame");
        }
    });
}

const Signal& find_signal(const Message& message, const std::string& name)
{
    const auto found = message.signals.find(name);
    if (found == message.signals.end()) {
        throw std::invalid_argument("unknown DBC signal " + name);
    }
    validate_signal(message, found->second, name);
    return found->second;
}

std::string root_multiplexor(const Message& message)
{
    std::string result;
    for (const auto& [name, signal] : message.signals) {
        if (signal.multiplex == "M") {
            if (!result.empty()) {
                throw std::invalid_argument("ambiguous DBC multiplexor");
            }
            result = name;
        }
    }
    return result;
}

Selection select_signal(const Message& message, const std::string& name)
{
    const auto& selected = find_signal(message, name);
    Selection result{selected, {}};
    std::set<std::string> seen{name};
    const Signal* current = &selected;
    while (!current->multiplex_selector.empty() ||
           (!current->multiplex.empty() && current->multiplex.front() == 'm')) {
        auto selector_name = current->multiplex_selector;
        auto ranges = current->multiplex_ranges;
        if (selector_name.empty()) {
            selector_name = root_multiplexor(message);
            const auto value = std::stoull(current->multiplex.substr(1));
            ranges.emplace_back(value, value);
        }
        if (!seen.insert(selector_name).second) {
            throw std::invalid_argument("DBC multiplex cycle for " + name);
        }
        current = &find_signal(message, selector_name);
        if (current->signed_value || current->floating_point ||
            current->multiplex.empty() || current->multiplex.back() != 'M') {
            throw std::invalid_argument("invalid DBC multiplexor for " + name);
        }
        result.selectors.emplace_back(*current, std::move(ranges));
    }
    return result;
}

Signal bench_signal(const Message& message, const std::string& name)
{
    const auto selection = select_signal(message, name);
    const auto& signal = selection.signal;
    if (!signal.multiplex.empty() || !selection.selectors.empty() || signal.floating_point ||
        !std::isfinite(signal.minimum) || !std::isfinite(signal.maximum) || signal.maximum < signal.minimum) {
        throw std::invalid_argument("invalid synthetic bench signal " + name);
    }
    return signal;
}

bool is_counter(const Signal& signal)
{
    return signal.width == 8 && !signal.signed_value && !signal.floating_point &&
           signal.scale == 1 && signal.offset == 0 && signal.multiplex.empty() && signal.multiplex_selector.empty();
}

std::optional<double> read_selection(const Frame& frame, const Selection& selected)
{
    for (const auto& [selector, ranges] : selected.selectors) {
        const auto raw = raw_value(frame, selector);
        if (std::none_of(ranges.begin(), ranges.end(), [raw](const auto& range) {
                return raw >= range.first && raw <= range.second;
            })) {
            return std::nullopt;
        }
    }
    const auto value = physical_value(frame, selected.signal);
    if (!std::isfinite(value)) {
        return std::nullopt;
    }
    return value;
}

}  // namespace

Mapping load_mapping(const std::filesystem::path& path)
{
    using Json = nlohmann::json;
    const auto mapping = Json::parse(open_input(path));
    if (!mapping.is_object()) {
        throw std::invalid_argument("expected a CAN mapping object");
    }
    return {mapping.at("feedback_message").get<std::string>(),
            mapping.at("speed_signal").get<std::string>(),
            mapping.at("wheel_angle_signal").get<std::string>(),
            mapping.value("command_message", ""), mapping.value("acceleration_signal", ""),
            mapping.value("wheel_angle_request_signal", ""), mapping.value("request_counter", ""),
            mapping.value("feedback_counter", "")};
}

Database load_dbc(const std::filesystem::path& path)
{
    // Only the records that define frame and selected-signal layout are required for decoding.
    static const std::regex message_pattern(R"(^\s*BO_\s+(\d+)\s+(\w+)\s*:\s*(\d+)\s+\S+)");
    static const std::regex signal_pattern(
        R"(^\s*SG_\s+(\w+)(?:\s+(M|m\d+M?))?\s*:\s*(\d+)\|(\d+)@([01])([+-])\s*\(\s*([^,]+),\s*([^\)]+)\)\s*\[\s*([^|]+)\|\s*([^\]]+)\])");
    static const std::regex float_pattern(R"(^\s*SIG_VALTYPE_\s+(\d+)\s+(\w+)\s*:\s*(\d+)\s*;)");
    static const std::regex mux_pattern(R"(^\s*SG_MUL_VAL_\s+(\d+)\s+(\w+)\s+(\w+)\s+([^;]+);)");
    static const std::regex range_pattern(R"(^\s*(\d+)\s*-\s*(\d+)\s*$)");
    static const std::regex fd_pattern(R"db(^\s*BA_\s+"VFrameFormat"\s+BO_\s+(\d+)\s+(14|15)\s*;)db");
    auto input = open_input(path);
    Database database;
    std::map<std::uint32_t, Message*> by_id;
    struct SignalAttribute {
        std::uint32_t id;
        std::string signal;
        int value;
    };
    struct MultiplexAttribute {
        std::uint32_t id;
        std::string signal;
        std::string selector;
        std::vector<MultiplexRange> ranges;
    };
    std::vector<SignalAttribute> attributes;
    std::vector<MultiplexAttribute> multiplexors;
    std::set<std::uint32_t> fd_frames;
    Message* current = nullptr;
    for (std::string line; std::getline(input, line);) {
        std::smatch parts;
        if (std::regex_search(line, parts, message_pattern)) {
            const auto dbc_id = std::stoull(parts[1].str());
            const bool extended = (dbc_id & extended_flag) != 0;
            const auto mask = extended ? extended_flag | extended_mask : standard_mask;
            if (dbc_id > mask || (dbc_id & ~std::uint64_t{mask}) != 0) {
                // DBC's pseudo-message for independent signals uses a reserved out-of-range ID.
                if (parts[2].str() == "VECTOR__INDEPENDENT_SIG_MSG") {
                    current = nullptr;
                    continue;
                }
                throw std::invalid_argument("invalid DBC frame ID");
            }
            const auto id = static_cast<std::uint32_t>(dbc_id);
            const auto size = std::stoul(parts[3].str());
            if (size > 64) {
                throw std::invalid_argument("invalid DBC frame size");
            }
            const auto [entry, inserted] = database.emplace(parts[2].str(),
                Message{id & (extended ? extended_mask : standard_mask), extended, static_cast<unsigned>(size), {}, size > 8});
            if (!inserted || !by_id.emplace(id, &entry->second).second) {
                throw std::invalid_argument("duplicate DBC frame");
            }
            current = &entry->second;
        } else if (current && std::regex_search(line, parts, signal_pattern)) {
            const auto start = std::stoul(parts[3].str());
            const auto width = std::stoul(parts[4].str());
            if (start > 511 || width > 64) {
                throw std::invalid_argument("invalid DBC signal bit range");
            }
            const Signal signal{static_cast<unsigned>(start), static_cast<unsigned>(width),
                parts[5] == "1", parts[6] == "-", std::stod(parts[7].str()), std::stod(parts[8].str()),
                std::stod(parts[9].str()), std::stod(parts[10].str()), parts[2].str()};
            if (!current->signals.emplace(parts[1].str(), signal).second) {
                throw std::invalid_argument("duplicate DBC signal");
            }
        } else if (std::regex_search(line, parts, float_pattern)) {
            attributes.push_back({static_cast<std::uint32_t>(std::stoul(parts[1].str())),
                                  parts[2].str(), std::stoi(parts[3].str())});
        } else if (std::regex_search(line, parts, mux_pattern)) {
            MultiplexAttribute attribute{static_cast<std::uint32_t>(std::stoul(parts[1].str())),
                                         parts[2].str(), parts[3].str(), {}};
            std::istringstream values(parts[4].str());
            for (std::string range; std::getline(values, range, ',');) {
                std::smatch bounds;
                if (!std::regex_match(range, bounds, range_pattern)) {
                    throw std::invalid_argument("invalid DBC multiplex range");
                }
                const auto first = std::stoull(bounds[1].str());
                const auto last = std::stoull(bounds[2].str());
                if (first > last) {
                    throw std::invalid_argument("reversed DBC multiplex range");
                }
                attribute.ranges.emplace_back(first, last);
            }
            multiplexors.push_back(std::move(attribute));
        } else if (std::regex_search(line, parts, fd_pattern)) {
            fd_frames.insert(static_cast<std::uint32_t>(std::stoul(parts[1].str())));
        }
    }
    if (input.bad()) {
        throw std::runtime_error("error reading " + path.string());
    }
    for (const auto& [id, name, value] : attributes) {
        if (const auto message = by_id.find(id); message != by_id.end()) {
            if (const auto signal = message->second->signals.find(name); signal != message->second->signals.end()) {
                signal->second.floating_point = value;
            }
        }
    }
    for (auto& [id, name, selector, ranges] : multiplexors) {
        if (const auto message = by_id.find(id); message != by_id.end()) {
            if (const auto signal = message->second->signals.find(name); signal != message->second->signals.end()) {
                auto& selected = signal->second;
                if (!selected.multiplex_selector.empty() && selected.multiplex_selector != selector) {
                    throw std::invalid_argument("multiple DBC multiplexors select " + name);
                }
                selected.multiplex_selector = selector;
                selected.multiplex_ranges.insert(selected.multiplex_ranges.end(), ranges.begin(), ranges.end());
            }
        }
    }
    for (const auto id : fd_frames) {
        if (const auto message = by_id.find(id); message != by_id.end()) {
            message->second->fd = true;
        }
    }
    return database;
}

FeedbackLayout make_feedback_layout(const Database& dbc, const Mapping& mapping)
{
    const auto& frame = find_message(dbc, mapping.feedback_message);
    return {frame.id, frame.extended, frame.size, select_signal(frame, mapping.speed_signal),
            select_signal(frame, mapping.wheel_angle_signal), std::nullopt, frame.fd};
}

BenchLayout make_bench_layout(const Database& dbc, const Mapping& mapping)
{
    const auto& frame = find_message(dbc, mapping.command_message);
    if (frame.fd) {
        throw std::invalid_argument("synthetic bench commands use classic CAN");
    }
    if (frame.signals.size() != 3 || mapping.acceleration_signal == mapping.wheel_angle_request_signal ||
        mapping.acceleration_signal == mapping.request_counter ||
        mapping.wheel_angle_request_signal == mapping.request_counter) {
        throw std::invalid_argument("bench command must contain exactly three mapped signals");
    }
    auto feedback = make_feedback_layout(dbc, mapping);
    feedback.counter = select_signal(find_message(dbc, mapping.feedback_message), mapping.feedback_counter);
    const auto counter = bench_signal(frame, mapping.request_counter);
    if (feedback.fd) {
        throw std::invalid_argument("synthetic bench feedback uses classic CAN");
    }
    if (!is_counter(counter) || !is_counter(feedback.counter->signal)) {
        throw std::invalid_argument("bench counters must be unsigned 8-bit identity signals");
    }
    return {feedback, frame.id, frame.extended, frame.size, bench_signal(frame, mapping.acceleration_signal),
            bench_signal(frame, mapping.wheel_angle_request_signal), counter};
}

std::optional<VehicleState> decode_feedback(const FeedbackLayout& layout, const Frame& frame, double time_s,
                                            std::optional<std::uint8_t> counter)
{
    if (frame.id != layout.id || frame.extended != layout.extended || frame.fd != layout.fd ||
        frame.size < layout.size) {
        return std::nullopt;
    }
    if (counter && (!layout.counter || read_selection(frame, *layout.counter) != *counter)) {
        return std::nullopt;
    }
    const auto speed = read_selection(frame, layout.speed);
    const auto angle = read_selection(frame, layout.angle);
    if (!speed || !angle) {
        return std::nullopt;
    }
    return VehicleState{time_s, *speed, *angle, "can"};
}

Frame encode_bench_request(const BenchLayout& layout, VehicleCommand command, std::uint8_t counter)
{
    Frame frame{layout.command_id, layout.extended, layout.size, {}};
    set_value(frame, layout.acceleration, command.acceleration_mps2);
    set_value(frame, layout.angle, command.front_wheel_angle_rad);
    set_value(frame, layout.counter, counter);
    return frame;
}

}  // namespace vehicle_interface::can
