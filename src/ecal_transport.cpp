#include "cli.hpp"
#include "vehicle_transport.hpp"

#ifdef VEHICLE_INTERFACE_WITH_PROTOBUF
#include "schemas/ControlData.pb.h"
#include "schemas/ManualControlData.pb.h"
#include "schemas/PixFeedbackData.pb.h"

#include <ecal/msg/protobuf/publisher.h>
#include <ecal/msg/protobuf/subscriber.h>
#include <google/protobuf/util/time_util.h>
#endif

#include <algorithm>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <ecal/ecal.h>
#include <ecal/pubsub/publisher.h>
#include <ecal/pubsub/subscriber.h>
#include <mutex>
#include <random>
#include <stdexcept>
#include <thread>

namespace vehicle_interface {
namespace {

using Clock = std::chrono::steady_clock;
using namespace std::chrono_literals;

class EcalSession {
public:
    explicit EcalSession(const std::string& name)
    {
        if (!eCAL::Initialize(name)) {
            throw std::runtime_error("eCAL initialization failed");
        }
    }
    ~EcalSession() { eCAL::Finalize(); }
};

template <typename T>
class Inbox {
public:
    void push(T item)
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (queue_.size() < 16) {
            queue_.push_back(std::move(item));
            available_.notify_one();
        }
    }

    std::optional<T> receive(Clock::time_point deadline)
    {
        std::unique_lock<std::mutex> lock(mutex_);
        if (!available_.wait_until(lock, deadline, [this] { return !queue_.empty(); })) {
            return std::nullopt;
        }
        auto result = std::move(queue_.front());
        queue_.pop_front();
        return result;
    }

private:
    std::mutex mutex_;
    std::condition_variable available_;
    std::deque<T> queue_;
};

void attach_json(eCAL::CSubscriber& subscriber, Inbox<std::string>& inbox)
{
    subscriber.SetReceiveCallback([&inbox](const auto&, const auto&, const eCAL::SReceiveCallbackData& data) {
        if (data.buffer && data.buffer_size > 0) {
            inbox.push(std::string(static_cast<const char*>(data.buffer), data.buffer_size));
        }
    });
}

std::string request_id()
{
    static constexpr char digits[] = "0123456789abcdef";
    std::random_device random;
    std::string id(32, '0');
    for (std::size_t index = 0; index < id.size(); index += 2) {
        const auto byte = random() & 0xff;
        id[index] = digits[byte >> 4];
        id[index + 1] = digits[byte & 0xf];
    }
    return id;
}

void publish(eCAL::CPublisher& publisher, const std::string& payload)
{
    publisher.Send(payload.data(), payload.size());
}

class EcalVehicle final : public VehicleBackend {
public:
    explicit EcalVehicle(const std::string& topic)
        : commands_(topic + "/command"), states_(topic + "/state")
    {
        attach_json(states_, inbox_);
    }

    ~EcalVehicle() override { states_.RemoveReceiveCallback(); }

    void wait_for_backend()
    {
        const auto deadline = Clock::now() + 10s;
        while (eCAL::Ok() && Clock::now() < deadline) {
            if (commands_.GetSubscriberCount() <= 0 || states_.GetPublisherCount() <= 0) {
                std::this_thread::sleep_for(50ms);
                continue;
            }
            const auto id = request_id();
            publish(commands_, encode_probe_json(id));
            const auto probe_deadline = std::min(deadline, Clock::now() + 250ms);
            while (Clock::now() < probe_deadline) {
                const auto payload = inbox_.receive(probe_deadline);
                if (payload && is_ready_response(*payload, id)) {
                    return;
                }
            }
        }
        throw std::runtime_error("vehicle backend readiness check timed out");
    }

    VehicleState step(VehicleCommand command, double dt_s) override
    {
        const auto id = request_id();
        publish(commands_, encode_step_json(id, command, dt_s));
        const auto deadline = Clock::now() + 3s;
        while (eCAL::Ok() && Clock::now() < deadline) {
            const auto payload = inbox_.receive(deadline);
            if (payload) {
                if (auto state = decode_state_response(*payload, id)) {
                    return *state;
                }
            }
        }
        throw std::runtime_error("vehicle state response timed out");
    }

private:
    Inbox<std::string> inbox_;
    eCAL::CPublisher commands_;
    eCAL::CSubscriber states_;
};

#ifdef VEHICLE_INTERFACE_WITH_PROTOBUF
struct ProtobufCommand {
    std::uint64_t frame_id;
    VehicleCommand command;
};

template <typename Message>
void attach_protobuf(eCAL::protobuf::CSubscriber<Message>& subscriber, Inbox<ProtobufCommand>& inbox)
{
    subscriber.SetReceiveCallback([&inbox](const auto&, const Message& message, auto, auto) {
        if (message.drive_mode() == Message::DM_ACCELERATION && message.frame_id() >= 0) {
            inbox.push({static_cast<std::uint64_t>(message.frame_id()),
                        {message.acceleration_mps2(), -message.steer_rad()}});
        }
    });
}

void serve_protobuf(const std::string& topic)
{
    constexpr double step_seconds = 0.1;
    SimulatedVehicle backend;
    double previous_speed = 0;
    Inbox<ProtobufCommand> inbox;
    eCAL::protobuf::CPublisher<autonome::PixFeedbackData> publisher(topic + "/pix_feedback");
    eCAL::protobuf::CSubscriber<autonome::ControlData> controller(topic + "/controller");
    eCAL::protobuf::CSubscriber<autonome::ManualControlData> manual(topic + "/joystick_ctrl");
    attach_protobuf(controller, inbox);
    attach_protobuf(manual, inbox);

    while (eCAL::Ok()) {
        if (const auto request = inbox.receive(Clock::now() + 100ms)) {
            try {
                const auto state = backend.step(request->command, step_seconds);
                autonome::PixFeedbackData packet;
                packet.set_frame_id(request->frame_id);
                *packet.mutable_timestamp() = google::protobuf::util::TimeUtil::GetCurrentTime();
                auto* vcu = packet.mutable_vcu_report();
                vcu->set_vehicle_speed_mps(static_cast<float>(state.speed_mps));
                vcu->set_vehicle_acc_mps2(static_cast<float>((state.speed_mps - previous_speed) / step_seconds));
                previous_speed = state.speed_mps;
                packet.mutable_steering_report()->set_steer_angle_actual_rad(
                    static_cast<float>(-state.front_wheel_angle_rad));
                publisher.Send(packet);
            } catch (const std::invalid_argument&) {
                continue;
            }
        }
    }

    controller.RemoveReceiveCallback();
    manual.RemoveReceiveCallback();
}
#endif

}  // namespace

void run_ecal_server(const std::string& topic, bool protobuf)
{
    const EcalSession session("vehicle-interface-ecal-server");
    if (protobuf) {
#ifdef VEHICLE_INTERFACE_WITH_PROTOBUF
        serve_protobuf(topic);
        return;
#else
        throw std::runtime_error("build with -DVEHICLE_INTERFACE_WITH_PROTOBUF=ON to serve protobuf");
#endif
    }

    SimulatedVehicle backend;
    Inbox<std::string> inbox;
    eCAL::CPublisher publisher(topic + "/state");
    eCAL::CSubscriber subscriber(topic + "/command");
    attach_json(subscriber, inbox);
    while (eCAL::Ok()) {
        if (const auto payload = inbox.receive(Clock::now() + 100ms)) {
            try {
                publish(publisher, reply_json(backend, *payload));
            } catch (const std::invalid_argument&) {
                continue;
            }
        }
    }
    subscriber.RemoveReceiveCallback();
}

void run_ecal_client(const std::string& topic, int steps)
{
    const EcalSession session("vehicle-interface-ecal-client");
    EcalVehicle backend(topic);
    backend.wait_for_backend();
    run_demo(backend, steps);
}

}  // namespace vehicle_interface
