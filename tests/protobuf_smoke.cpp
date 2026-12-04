#include "schemas/ControlData.pb.h"
#include "schemas/ManualControlData.pb.h"
#include "schemas/PixFeedbackData.pb.h"

#include <chrono>
#include <cmath>
#include <condition_variable>
#include <ecal/ecal.h>
#include <ecal/msg/protobuf/publisher.h>
#include <ecal/msg/protobuf/subscriber.h>
#include <iostream>
#include <mutex>
#include <stdexcept>
#include <thread>

using namespace std::chrono_literals;

template <typename Command>
void wait_for_data_path(eCAL::protobuf::CPublisher<Command>& publisher, std::mutex& mutex,
                        std::condition_variable& ready, const autonome::PixFeedbackData& feedback,
                        std::uint64_t probe_id)
{
    Command probe;
    probe.set_frame_id(probe_id);
    probe.set_drive_mode(Command::DM_ACCELERATION);
    const auto deadline = std::chrono::steady_clock::now() + 3s;
    while (std::chrono::steady_clock::now() < deadline) {
        publisher.Send(probe);
        std::unique_lock<std::mutex> lock(mutex);
        if (ready.wait_for(lock, 200ms, [&] { return feedback.frame_id() == probe_id; })) {
            return;
        }
    }
    throw std::runtime_error("the discovered protobuf data path did not become ready");
}

template <typename Command>
void verify_exchange(eCAL::protobuf::CPublisher<Command>& publisher, std::mutex& mutex,
                     std::condition_variable& ready, const autonome::PixFeedbackData& feedback,
                     std::uint64_t id, float speed)
{
    Command command;
    command.set_frame_id(id);
    command.set_drive_mode(Command::DM_ACCELERATION);
    command.set_acceleration_mps2(1.0F);
    command.set_steer_rad(0.2F);
    publisher.Send(command);
    std::unique_lock<std::mutex> lock(mutex);
    if (!ready.wait_for(lock, 3s, [&] { return feedback.frame_id() == id; })) {
        throw std::runtime_error("no protobuf feedback for command frame " + std::to_string(id));
    }
    if (std::abs(feedback.vcu_report().vehicle_speed_mps() - speed) > 1e-6F ||
        feedback.steering_report().steer_angle_actual_rad() != 0.2F ||
        !feedback.has_timestamp() || feedback.has_bms_report()) {
        throw std::runtime_error("incorrect simulated fields in protobuf feedback");
    }
}

void verify_topics(const std::string& topic)
{
    std::mutex mutex;
    std::condition_variable ready;
    autonome::PixFeedbackData feedback;

    eCAL::protobuf::CPublisher<autonome::ControlData> controller(topic + "/controller");
    eCAL::protobuf::CPublisher<autonome::ManualControlData> manual(topic + "/joystick_ctrl");
    eCAL::protobuf::CSubscriber<autonome::PixFeedbackData> state(topic + "/pix_feedback");
    state.SetReceiveCallback([&](const auto&, const auto& message, auto, auto) {
        std::lock_guard<std::mutex> lock(mutex);
        feedback = message;
        ready.notify_one();
    });

    const auto deadline = std::chrono::steady_clock::now() + 8s;
    while (controller.GetSubscriberCount() == 0 || manual.GetSubscriberCount() == 0 ||
           state.GetPublisherCount() == 0) {
        if (std::chrono::steady_clock::now() >= deadline) {
            throw std::runtime_error("protobuf endpoints did not discover each other");
        }
        std::this_thread::sleep_for(50ms);
    }
    wait_for_data_path(controller, mutex, ready, feedback, 11);
    wait_for_data_path(manual, mutex, ready, feedback, 12);
    verify_exchange(controller, mutex, ready, feedback, 41, 0.1F);
    verify_exchange(manual, mutex, ready, feedback, 42, 0.2F);
    state.RemoveReceiveCallback();
}

int main(int argc, char** argv)
{
    if (argc != 2 || !eCAL::Initialize("vehicle-interface-protobuf-smoke")) {
        return 1;
    }
    int status = 0;
    try {
        verify_topics(argv[1]);
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        status = 1;
    }
    eCAL::Finalize();
    return status;
}
