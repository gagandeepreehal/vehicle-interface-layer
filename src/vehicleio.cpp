#include "vehicleio.hpp"
#include "validation.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace vehicle_interface {

void validate_step(VehicleCommand command, double dt_s)
{
    if (!std::isfinite(command.acceleration_mps2) ||
        !std::isfinite(command.front_wheel_angle_rad)) {
        throw std::invalid_argument("expected finite command values");
    }
    if (!std::isfinite(dt_s) || dt_s <= 0 || dt_s > 1) {
        throw std::invalid_argument("step duration must be in (0, 1] seconds");
    }
}

VehicleState SimulatedVehicle::step(VehicleCommand command, double dt_s)
{
    validate_step(command, dt_s);
    const auto acceleration = std::clamp(command.acceleration_mps2, -3.0, 3.0);
    const auto angle = std::clamp(command.front_wheel_angle_rad, -0.5, 0.5);
    time_s_ += dt_s;
    speed_mps_ = std::max(0.0, speed_mps_ + acceleration * dt_s);
    return {time_s_, speed_mps_, angle, "simulation"};
}

}  // namespace vehicle_interface
