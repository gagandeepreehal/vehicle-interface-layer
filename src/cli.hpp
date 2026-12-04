#pragma once

#include "vehicleio.hpp"

#include <string>

namespace vehicle_interface {
void run_demo(VehicleBackend& backend, int steps);
void run_ecal_server(const std::string& topic, bool protobuf);
void run_ecal_client(const std::string& topic, int steps);
}
