#include "vehicleio.hpp"
#include "vehicle_transport.hpp"

#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>

using namespace vehicle_interface;

void require(bool condition, const char* message)
{
    if (!condition) {
        throw std::runtime_error(message);
    }
}

void expect_invalid(SimulatedVehicle& vehicle, const std::string& payload)
{
    try {
        reply_json(vehicle, payload);
    } catch (const std::invalid_argument&) {
        return;
    }
    throw std::runtime_error("invalid envelope accepted: " + payload);
}

int main()
{
    try {
        SimulatedVehicle vehicle;
        const auto first = vehicle.step({100, 9}, 0.5);
        require(first.speed_mps == 1.5 && first.front_wheel_angle_rad == 0.5,
                "simulator did not clamp acceleration and wheel angle");
        require(first.time_s == 0.5 && first.backend == "simulation", "unexpected first state");

        const auto step = reply_json(vehicle,
            R"({"version":1,"id":"case","dt_s":0.5,"command":{"acceleration_mps2":-3,"front_wheel_angle_rad":0.25}})");
        require(step == R"({"id":"case","state":{"backend":"simulation","front_wheel_angle_rad":0.25,"speed_mps":0.0,"time_s":1.0},"version":1})",
                "unexpected step envelope");
        const auto reply = decode_state_response(step, "case");
        require(reply && reply->speed_mps == 0.0, "matching ID did not return state");
        require(!decode_state_response(step, "other"), "mismatched request ID returned a state");
        require(reply_json(vehicle, R"({"version":1,"id":"probe","kind":"probe"})") ==
                    R"({"id":"probe","kind":"ready","version":1})", "unexpected readiness envelope");
        expect_invalid(vehicle, R"({"version":1,"id":"bad","dt_s":-1})");
        expect_invalid(vehicle, R"({"version":2,"id":"bad","kind":"probe"})");
        expect_invalid(vehicle, R"({"version":1,"id":"","kind":"probe"})");
        expect_invalid(vehicle, R"({"version":1,"id":"bad","dt_s":true,"command":{"acceleration_mps2":1,"front_wheel_angle_rad":0}})");
        expect_invalid(vehicle, R"({"version":1,"id":"bad","dt_s":0.1,"command":{"acceleration_mps2":1e999,"front_wheel_angle_rad":0}})");
        try {
            vehicle.step({std::numeric_limits<double>::quiet_NaN(), 0}, 0.1);
            throw std::runtime_error("invalid native command accepted");
        } catch (const std::invalid_argument&) {
        }
        const auto stationary = vehicle.step({-100, 0}, 0.25);
        require(stationary.time_s == 1.25 && stationary.speed_mps == 0, "invalid input or a probe advanced the simulation");
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
