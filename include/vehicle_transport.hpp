#pragma once

#include "vehicleio.hpp"

#include <optional>
#include <string>
#include <string_view>

namespace vehicle_interface {

std::string encode_state_json(const VehicleState& state);
std::string encode_probe_json(std::string_view id);
std::string encode_step_json(std::string_view id, VehicleCommand command, double dt_s);
std::string reply_json(VehicleBackend& backend, std::string_view request);
bool is_ready_response(std::string_view response, std::string_view id);
std::optional<VehicleState> decode_state_response(std::string_view response, std::string_view id);

}  // namespace vehicle_interface
