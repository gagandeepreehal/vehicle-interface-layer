#include "cli.hpp"
#include "vehicle_transport.hpp"
#ifdef __linux__
#include "vehicle_socketcan.hpp"
#endif

#include <charconv>
#include <iostream>
#include <stdexcept>
#include <string_view>

namespace vehicle_interface {

void run_demo(VehicleBackend& backend, int steps)
{
    for (int index = 0; index < steps; ++index) {
        const double acceleration = index < steps / 2 ? 1.0 : -0.5;
        std::cout << encode_state_json(backend.step({acceleration, 0.1}, 0.1)) << '\n';
    }
}

}  // namespace vehicle_interface

namespace {
using namespace vehicle_interface;

constexpr char usage[] =
    "Usage: vehicle-interface {demo|ecal-server|ecal-client|can-monitor}\n"
    "       [--steps N] [--topic PREFIX] [--channel INTERFACE]\n"
    "       [--dbc PATH] [--mapping PATH] [--protobuf]\n";

struct Options {
    std::string mode;
    int steps = 20;
    bool protobuf = false;
    std::string topic = "vehicle-interface/demo";
    std::string channel = "can0";
    std::string dbc;
    std::string mapping;
};

int positive_int(std::string_view value)
{
    if (!value.empty() && value.front() == '+') {
        value.remove_prefix(1);
    }
    int parsed = 0;
    const auto [end, error] = std::from_chars(value.data(), value.data() + value.size(), parsed);
    if (error != std::errc{} || end != value.data() + value.size() || parsed < 1) {
        throw std::invalid_argument("--steps must be a positive integer");
    }
    return parsed;
}

Options parse(int argc, char** argv)
{
    Options options;
    for (int index = 1; index < argc; ++index) {
        const std::string_view argument = argv[index];
        if (argument.substr(0, 2) != "--") {
            if (!options.mode.empty()) {
                throw std::invalid_argument("unexpected argument " + std::string(argument));
            }
            options.mode = argument;
            continue;
        }
        if (argument == "--protobuf") {
            options.protobuf = true;
            continue;
        }
        const auto separator = argument.find('=');
        const auto option = argument.substr(0, separator);
        std::string_view value;
        if (separator != std::string_view::npos) {
            value = argument.substr(separator + 1);
        } else {
            if (++index == argc || std::string_view(argv[index]).substr(0, 2) == "--") {
                throw std::invalid_argument("missing value for " + std::string(option));
            }
            value = argv[index];
        }
        if (option == "--steps") {
            options.steps = positive_int(value);
        } else if (option == "--topic") {
            options.topic = value;
        } else if (option == "--channel") {
            options.channel = value;
        } else if (option == "--dbc") {
            options.dbc = value;
        } else if (option == "--mapping") {
            options.mapping = value;
        } else {
            throw std::invalid_argument("unknown option " + std::string(option));
        }
    }
    if (options.mode != "demo" && options.mode != "ecal-server" && options.mode != "ecal-client" &&
        options.mode != "can-monitor") {
        throw std::invalid_argument("choose a vehicle-interface mode");
    }
    if (options.mode == "can-monitor" && (options.dbc.empty() || options.mapping.empty())) {
        throw std::invalid_argument("can-monitor requires --dbc and --mapping");
    }
    if (options.protobuf && (options.mode != "ecal-server" || options.topic.empty())) {
        throw std::invalid_argument("--protobuf requires ecal-server and a nonempty topic prefix");
    }
    return options;
}

void run(const Options& options)
{
    if (options.mode == "demo") {
        SimulatedVehicle backend;
        run_demo(backend, options.steps);
    } else if (options.mode == "can-monitor") {
#ifdef __linux__
        CanMonitor monitor(options.channel, options.dbc, options.mapping);
        for (int index = 0; index < options.steps; ++index) {
            std::cout << encode_state_json(monitor.read_state()) << std::endl;
        }
#else
        throw std::runtime_error("SocketCAN requires Linux");
#endif
    } else {
#ifdef VEHICLE_INTERFACE_WITH_ECAL
        if (options.mode == "ecal-server") {
            run_ecal_server(options.topic, options.protobuf);
        } else {
            run_ecal_client(options.topic, options.steps);
        }
#else
        throw std::runtime_error("build with -DVEHICLE_INTERFACE_WITH_ECAL=ON to use eCAL modes");
#endif
    }
}
}  // namespace

int main(int argc, char** argv)
{
    for (int index = 1; index < argc; ++index) {
        const std::string_view argument = argv[index];
        if (argument == "--help" || argument == "-h") {
            std::cout << usage;
            return 0;
        }
    }
    Options options;
    try {
        options = parse(argc, argv);
    } catch (const std::invalid_argument& error) {
        std::cerr << usage << "vehicle-interface: " << error.what() << '\n';
        return 2;
    }
    try {
        run(options);
    } catch (const std::exception& error) {
        std::cerr << "vehicle-interface: " << error.what() << '\n';
        return 1;
    }
}
