#include "can.hpp"
#ifdef __linux__
#include "can_socket.hpp"
#include "vehicle_socketcan.hpp"

#include <future>
#endif

#include <cmath>
#include <filesystem>
#include <iostream>
#include <stdexcept>

using namespace vehicle_interface;
using namespace vehicle_interface::can;

void require(bool condition, const char* message)
{
    if (!condition) {
        throw std::runtime_error(message);
    }
}

#ifdef __linux__
void verify_vcan_exchange(const std::string& channel, const std::filesystem::path& examples)
{
    using namespace std::chrono_literals;
    const auto dbc = examples / "bench.dbc";
    const auto mapping = examples / "bench-mapping.json";
    Socket ecu(channel, 256, false, true);
    Socket read_only_socket(channel, 257, false, false);
    VcanBench bench(channel, dbc, mapping);
    CanMonitor monitor(channel, dbc, mapping);
    try {
        read_only_socket.send({257, false, 8, {}}, Clock::now() + 1s);
        throw std::runtime_error("receive-only socket transmitted a frame");
    } catch (const std::logic_error&) {
    }

    auto responder = std::async(std::launch::async, [&ecu] {
        const auto command = ecu.receive(Clock::now() + 2s);
        require(command && command->data == Frame::Data{0x7d, 0x00, 0x9c, 0xff, 1, 0, 0, 0},
                "vcan command bytes did not reach the synthetic ECU");
        ecu.send({257, false, 8, {0, 0, 0, 0, 0, 0, 0, 0}}, Clock::now() + 1s);
        ecu.send({257, false, 8, {0xee, 0x02, 0x9c, 0xff, 1, 0, 0, 0}}, Clock::now() + 1s);
    });
    const auto state = bench.step({1.25, -0.1}, 0.1);
    responder.get();
    require(state.speed_mps == 7.5 && state.front_wheel_angle_rad == -0.1,
            "bench did not wait for matching vcan feedback");
    const auto stale = monitor.read_state();
    const auto current = monitor.read_state();
    require(stale.speed_mps == 0 && current.speed_mps == 7.5,
            "receive-only monitor did not acquire both frames");
}
#endif

int main(int argc, char** argv)
{
    try {
        require(argc >= 2, "usage: vehicle_can_smoke EXAMPLES [VCAN]");
        const auto examples = std::filesystem::path(argv[1]);
        const auto mapping = load_mapping(examples / "bench-mapping.json");
        const auto dbc = load_dbc(examples / "bench.dbc");
        const auto layout = make_bench_layout(dbc, mapping);

        const auto request = encode_bench_request(layout, {1.25, -0.1}, 2);
        require(request.id == 256 && !request.extended && request.size == 8, "incorrect command frame");
        require(request.data == Frame::Data{0x7d, 0x00, 0x9c, 0xff, 0x02, 0, 0, 0},
                "wrong CAN bit encoding for the command");

        const Frame stale{257, false, 8, {0xee, 0x02, 0x9c, 0xff, 0x01, 0, 0, 0}};
        require(!decode_feedback(layout.feedback, stale, 0.1, std::uint8_t{2}),
                "stale feedback counter accepted");
        require(decode_feedback(layout.feedback, stale, 0.1).has_value(),
                "receive-only decoder improperly required a counter");
        auto matching = stale;
        matching.data[4] = 2;
        const auto state = decode_feedback(layout.feedback, matching, 0.2, std::uint8_t{2});
        require(state && state->speed_mps == 7.5 && state->front_wheel_angle_rad == -0.1 &&
                    state->backend == "can" && state->time_s == 0.2, "incorrect feedback state");

        auto wrong_type = matching;
        wrong_type.extended = true;
        require(!decode_feedback(layout.feedback, wrong_type, 0.2), "wrong CAN frame type accepted");
        wrong_type = matching;
        wrong_type.size = 4;
        require(!decode_feedback(layout.feedback, wrong_type, 0.2), "truncated CAN frame accepted");

        const Frame motorola{0x123, false, 8, {0x01, 0x23, 0xff, 0xf0, 0, 0, 0, 0}};
        const auto regression_dbc = load_dbc(examples.parent_path() / "tests" / "motorola.dbc");
        const auto motorola_layout = make_feedback_layout(regression_dbc,
            {"MotorolaFeedback", "Speed", "Angle"});
        const auto motorola_state = decode_feedback(motorola_layout, motorola, 0.3);
        require(motorola_state && std::abs(motorola_state->speed_mps - 29.1) < 1e-12 && motorola_state->front_wheel_angle_rad == -2,
                "incorrect Motorola signedness, byte order, scaling or offset");

        Frame mux{0x124, true, 8, {0x42, 0xee, 0x02, 0, 0, 0x80, 0xbe, 0}};
        const auto mux_layout = make_feedback_layout(regression_dbc, {"MultiplexFeedback", "Speed", "Angle"});
        const auto mux_state = decode_feedback(mux_layout, mux, 0.4);
        require(mux_state && mux_state->speed_mps == 7.5 && mux_state->front_wheel_angle_rad == -0.25,
                "nested multiplex range and IEEE float did not decode");
        mux.data[0] = 0x43;
        require(!decode_feedback(mux_layout, mux, 0.4), "inactive parent multiplexor accepted");
        mux.data[0] = 0x52;
        require(!decode_feedback(mux_layout, mux, 0.4), "inactive child multiplexor accepted");

        Frame fd{0x125, false, 12, {0, 0, 0, 0, 0, 0, 0, 0, 0xee, 0x02, 0x9c, 0xff}, true};
        const auto fd_layout = make_feedback_layout(regression_dbc, {"CanFdFeedback", "Speed", "Angle"});
        const auto fd_state = decode_feedback(fd_layout, fd, 0.5);
        require(fd_state && fd_state->speed_mps == 7.5 && fd_state->front_wheel_angle_rad == -0.1,
                "CAN FD feedback after byte 8 did not decode");
        fd.fd = false;
        require(!decode_feedback(fd_layout, fd, 0.5), "classic frame matched CAN FD layout");

        try {
            encode_bench_request(layout, {3.5, 0}, 3);
            throw std::runtime_error("out-of-range bench command was encoded");
        } catch (const std::invalid_argument&) {
        }

#ifdef __linux__
        try {
            VcanBench bench("lo", examples / "bench.dbc", examples / "bench-mapping.json");
            throw std::runtime_error("bench accepted a non-vcan interface");
        } catch (const std::invalid_argument& error) {
            require(std::string(error.what()).find("requires a Linux vcan") != std::string::npos,
                    "unexpected non-vcan error");
        }
        if (argc == 3) {
            verify_vcan_exchange(argv[2], examples);
        }
#endif
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
