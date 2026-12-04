#include "vehicle_transport.hpp"
#include "validation.hpp"

#include <algorithm>
#include <cmath>
#include <nlohmann/json.hpp>
#include <stdexcept>

namespace vehicle_interface {
namespace {

using Json = nlohmann::json;

double number(const Json& value)
{
    if (!value.is_number() || !std::isfinite(value.get<double>())) {
        throw std::invalid_argument("expected a finite number");
    }
    return value.get<double>();
}

void validate_id(std::string_view id)
{
    const auto characters = std::count_if(id.begin(), id.end(), [](unsigned char byte) {
        return (byte & 0xc0) != 0x80;  // Count UTF-8 leading bytes.
    });
    if (characters < 1 || characters > 64) {
        throw std::invalid_argument("invalid request ID");
    }
}

Json parse_envelope(std::string_view payload)
{
    const auto message = Json::parse(payload.begin(), payload.end());
    if (!message.is_object() || message.value("version", Json{}) != Json(1)) {
        throw std::invalid_argument("expected a version 1 vehicle message");
    }
    return message;
}

Json state_object(const VehicleState& state)
{
    if (!std::isfinite(state.time_s) || state.time_s < 0 ||
        !std::isfinite(state.speed_mps) || !std::isfinite(state.front_wheel_angle_rad) ||
        state.backend.empty()) {
        throw std::invalid_argument("invalid vehicle state");
    }
    return {{"time_s", state.time_s}, {"speed_mps", state.speed_mps},
            {"front_wheel_angle_rad", state.front_wheel_angle_rad}, {"backend", state.backend}};
}

}  // namespace

std::string encode_state_json(const VehicleState& state)
{
    return state_object(state).dump();
}

std::string encode_probe_json(std::string_view id)
{
    validate_id(id);
    return Json{{"version", 1}, {"id", id}, {"kind", "probe"}}.dump();
}

std::string encode_step_json(std::string_view id, VehicleCommand command, double dt_s)
{
    validate_id(id);
    validate_step(command, dt_s);
    return Json{{"version", 1}, {"id", id}, {"dt_s", dt_s},
                {"command", {{"acceleration_mps2", command.acceleration_mps2},
                             {"front_wheel_angle_rad", command.front_wheel_angle_rad}}}}.dump();
}

std::string reply_json(VehicleBackend& backend, std::string_view payload)
{
    try {
        const auto request = parse_envelope(payload);
        const auto& id = request.at("id").get_ref<const std::string&>();
        validate_id(id);
        if (request.value("kind", Json{}) == Json("probe")) {
            return Json{{"version", 1}, {"id", id}, {"kind", "ready"}}.dump();
        }
        const auto& command = request.at("command");
        if (!command.is_object() || command.size() != 2) {
            throw std::invalid_argument("expected acceleration and front-wheel angle");
        }
        const auto dt_s = number(request.at("dt_s"));
        const VehicleCommand values{number(command.at("acceleration_mps2")),
                                    number(command.at("front_wheel_angle_rad"))};
        validate_step(values, dt_s);
        return Json{{"version", 1}, {"id", id}, {"state", state_object(backend.step(values, dt_s))}}.dump();
    } catch (const Json::exception& error) {
        throw std::invalid_argument(error.what());
    }
}

bool is_ready_response(std::string_view response, std::string_view id)
{
    try {
        const auto message = parse_envelope(response);
        return message.value("id", Json{}) == Json(id) && message.value("kind", Json{}) == Json("ready");
    } catch (const Json::exception&) {
        return false;
    } catch (const std::invalid_argument&) {
        return false;
    }
}

std::optional<VehicleState> decode_state_response(std::string_view response, std::string_view id)
{
    try {
        const auto message = parse_envelope(response);
        if (message.value("id", Json{}) != Json(id)) {
            return std::nullopt;
        }
        const auto& state = message.at("state");
        if (!state.is_object() || state.size() != 4) {
            return std::nullopt;
        }
        VehicleState result{number(state.at("time_s")), number(state.at("speed_mps")),
                            number(state.at("front_wheel_angle_rad")), state.at("backend").get<std::string>()};
        if (result.time_s >= 0 && !result.backend.empty()) {
            return result;
        }
    } catch (const Json::exception&) {
    } catch (const std::invalid_argument&) {
    }
    return std::nullopt;
}

}  // namespace vehicle_interface
