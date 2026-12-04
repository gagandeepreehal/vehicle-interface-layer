#pragma once

#include "vehicleio.hpp"

#include <chrono>
#include <filesystem>
#include <memory>
#include <string>

namespace vehicle_interface {

// Linux SocketCAN feedback acquisition with an explicit DBC mapping.
class CanMonitor {
public:
    CanMonitor(const std::string& channel, const std::filesystem::path& dbc,
               const std::filesystem::path& mapping,
               std::chrono::milliseconds timeout = std::chrono::seconds(1));
    ~CanMonitor();

    VehicleState read_state();

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

// Sends a synthetic request on Linux vcan and waits for its echoed counter.
class VcanBench final : public VehicleBackend {
public:
    VcanBench(const std::string& channel, const std::filesystem::path& dbc,
              const std::filesystem::path& mapping,
              std::chrono::milliseconds timeout = std::chrono::seconds(1));
    ~VcanBench();

    VehicleState step(VehicleCommand command, double dt_s) override;

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

}  // namespace vehicle_interface
