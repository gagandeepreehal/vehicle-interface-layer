# Vehicle interface layer

A standalone C++17 vehicle I/O sample with a simulator, eCAL command and feedback exchange, and a Linux SocketCAN feedback monitor. The CMake module follows the SDK layout with the interface in `include/vehicleio.hpp`, its implementation in `src/vehicleio.cpp`, and the executable entry point in `src/main.cpp`.

## Build and run

Use CMake 3.20 or newer and a C++17 compiler. CMake uses an installed nlohmann/json package or downloads the pinned release on the first configure.

```sh
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --parallel
ctest --test-dir build --output-on-failure
./build/vehicle-interface demo --steps 20
```

`VehicleBackend::step(command, dt_s)` accepts requested acceleration in m/s², front road wheel angle in radians, and a timestep in seconds. The timestep must be in `(0, 1]` and all inputs must be finite. The result gives elapsed time, forward speed, front wheel angle, and backend identity. Positive acceleration increases forward speed. Positive wheel angle means left. The simulator clamps acceleration to ±3 m/s² and angle to ±0.5 rad. It echoes the clamped steering angle in feedback and models longitudinal motion.

```cpp
#include "vehicleio.hpp"

vehicle_interface::SimulatedVehicle vehicle;
auto state = vehicle.step({1.0, 0.1}, 0.1);
```

Implement `VehicleBackend` to connect a simulator or offline replay. CMake exposes the `vehicle_interface` library target for use from a parent project.

## eCAL JSON example

Install the [eCAL 6.1 SDK](https://eclipse-ecal.github.io/ecal/v6.1/getting_started/howto/setup/cpp.html) and enable its transport.

```sh
cmake -S . -B build -DVEHICLE_INTERFACE_WITH_ECAL=ON
cmake --build build --parallel
ECAL_DATA="$PWD/examples" ./build/vehicle-interface ecal-server --topic vehicle-interface/demo
# In another terminal
ECAL_DATA="$PWD/examples" ./build/vehicle-interface ecal-client --topic vehicle-interface/demo --steps 20
```

Run one server and one client per topic prefix. The supplied `examples/ecal.yaml` uses local shared-memory discovery. The client probes for readiness before sending commands and times out if feedback is missing. It sends each command once. eCAL may print SDK diagnostics alongside the client’s JSON state rows.

The client publishes this UTF-8 JSON envelope on `PREFIX/command`.

```json
{"version":1,"id":"sample-1","dt_s":0.1,"command":{"acceleration_mps2":1.0,"front_wheel_angle_rad":0.1}}
```

The simulated server echoes the request ID on `PREFIX/state`.

```json
{"version":1,"id":"sample-1","state":{"time_s":0.1,"speed_mps":0.1,"front_wheel_angle_rad":0.1,"backend":"simulation"}}
```

For readiness, send an envelope with `version`, `id`, and `"kind":"probe"`. The response carries the same version and ID with `"kind":"ready"`.

## Shared protobuf example

The optional protobuf server uses the [published shared definitions](https://github.com/gagandeepreehal/map-labelling-toolkit/tree/a015c7a8976698405ea0e20008caa995ecb00486/schemas) in `schemas/`. Install the protobuf C++ runtime, headers, and `protoc` alongside the eCAL SDK.

```sh
cmake -S . -B build -DVEHICLE_INTERFACE_WITH_ECAL=ON -DVEHICLE_INTERFACE_WITH_PROTOBUF=ON
cmake --build build --parallel
ECAL_DATA="$PWD/examples" ./build/vehicle-interface ecal-server --protobuf --topic vehicle-interface/demo
```

The simulator accepts `autonome.ControlData` on `PREFIX/controller` and `autonome.ManualControlData` on `PREFIX/joystick_ctrl`. Each `DM_ACCELERATION` message advances the same simulator by 0.1 seconds using the requested acceleration and right-positive steering angle. The server publishes `autonome.PixFeedbackData` on `PREFIX/pix_feedback` with the input frame ID, a timestamp, simulated speed, acceleration, and steering. The CTest peer in `tests/protobuf_smoke.cpp` demonstrates how to publish both input types and read the feedback.

## Linux SocketCAN

Configure your Linux CAN interface for the bus and provide a DBC and an explicit mapping of the feedback message, speed signal, and front-wheel angle signal. The mapped values must already be in m/s and radians. The monitor receives classic CAN and CAN FD feedback. It decodes standard and extended IDs, Intel and Motorola signal order, signed and IEEE floating-point values, scaling, and DBC multiplexing.

```sh
./build/vehicle-interface can-monitor --channel can0 --dbc vehicle.dbc --mapping vehicle-mapping.json
```

The included bench DBC and mapping describe a synthetic request with acceleration, front-wheel angle, and an 8-bit counter. A simulated peer echoes the counter in feedback. The C++ `VcanBench` implements the same step interface and uses Linux virtual CAN. The kernel interface-type check runs before binding and again before allowing bench writes.

```sh
# Run against an existing Linux vcan interface
./build/vehicle_can_smoke examples vcan0
```

## License

Project code and bundled schemas are available under the [MIT License](LICENSE).
