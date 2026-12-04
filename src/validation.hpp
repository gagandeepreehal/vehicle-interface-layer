#pragma once

#include "vehicleio.hpp"

namespace vehicle_interface {
void validate_step(VehicleCommand command, double dt_s);
}
