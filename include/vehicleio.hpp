#pragma once

#include <string>

namespace vehicle_interface {

struct VehicleCommand {
    double acceleration_mps2;
    double front_wheel_angle_rad;
};

struct VehicleState {
    double time_s;
    double speed_mps;
    double front_wheel_angle_rad;
    std::string backend;
};

class VehicleBackend {
public:
    virtual ~VehicleBackend() = default;
    virtual VehicleState step(VehicleCommand command, double dt_s) = 0;
};

class SimulatedVehicle final : public VehicleBackend {
public:
    VehicleState step(VehicleCommand command, double dt_s) override;

private:
    double time_s_ = 0.0;
    double speed_mps_ = 0.0;
};

}  // namespace vehicle_interface
