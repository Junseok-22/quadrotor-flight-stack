# Ground station (ROS 2)

[`ros2_ws/src/qr_ground`](../ros2_ws/src/qr_ground/) turns the flight controller's telemetry into standard ROS 2 topics. Foxglove watches them live, and rosbag records them to MCAP. The ground station sees only what a flight controller would send over a radio. From a simulation, a second message carries the truth, so the estimate can be judged against it.

```mermaid
flowchart LR
  FW["firmware on the emulated STM32<br/>TELEM, 50 Hz"] -- "USART3<br/>(bridge link)" --> HIL["qsim_hil --telemetry<br/>+ TRUTH, 50 Hz"]
  SIM["qsim_telemetry<br/>the estimated-flight sim, real time<br/>TELEM + TRUTH"]
  HIL -- "UDP :14560" --> GS["qr_ground<br/>telemetry node"]
  SIM -- "UDP :14560" --> GS
  GS -- "/qr/* · /tf · /diagnostics" --> FB["foxglove_bridge<br/>ws://localhost:8765"]
  GS -- "/qr/* · /tf · /diagnostics" --> BAG["ros2 bag record<br/>MCAP"]
```

![ground station](plots/ground_station.png)

The image is rendered from a recorded 60 s flight ([`plot_bag_dashboard.py`](../scripts/plot_bag_dashboard.py)), with the panels of the committed Foxglove layout. In the flight, the controller flies the estimated-flight simulator's figure-8 on the EKF.
- **The vehicle flies its estimate onto the setpoint** (blue on orange). The truth (grey) sits about 0.5 m away: the GPS's drift, which nothing on board can see.
- **The filter knows it.** The estimate − truth error stays inside ±3σ, and the 3σ ellipsoid covers the truth.

**From the firmware.** With the firmware in the loop (`hover_est`, through `record_flight.sh --hil`), the recording held 299 TELEM frames for 6000 steps: every one the firmware sent after its estimator started, with no sequence gaps and no undecodable datagrams. Its diagnostics are the firmware's own figures: worst estimator step 471 µs and worst rate-loop step 500 µs, measured with the MCU's cycle counter. The HIL run is slower than real time, so that bag spans 263 s of wall time for 6 s of flight.

## Messages
Both use the bridge protocol's framing ([bridge_proto.h](../firmware/lib/bridge/bridge_proto.h)): COBS, CRC-16/CCITT-FALSE, little-endian, one frame per UDP datagram.

| Message | From | Content | Size |
|---|---|---|---|
| `TELEM` (0x03) | the flight controller, 50 Hz | the estimate (position, velocity, attitude) and its 1σ per axis; gyro and accelerometer bias; position setpoint; rotor commands; estimator status (running, armed); measurements rejected; the worst rate-loop and estimator step of the last 20 ms | 135 B body |
| `TRUTH` (0x04) | the simulator, 50 Hz | true position, velocity and attitude, and the reference | 60 B body |

**Where TELEM comes from.** The firmware builds it in the rate task, every 20th frame. The rate task is the bridge's only writer, so the transmit ring keeps its single producer. TELEM adds about 140 B every 20 ms to the 31 B-per-millisecond MOTOR stream. `qsim_hil` collects the TELEM frames from the link and forwards them unchanged.

**Decoder checks.** The ground station decodes in pure Python ([`proto.py`](../ros2_ws/src/qr_ground/qr_ground/proto.py)). It's pinned to the C encoder by a shared golden frame: the C unit test and the Python test assert the same bytes, signed zero included. CI runs the Python test without ROS.

## Topics
| Topic | Type | |
|---|---|---|
| `/qr/estimate/odom` | `nav_msgs/Odometry` | the estimate, with the filter's position and attitude variances in the covariance |
| `/qr/estimate/pose`, `/qr/truth/pose` | `geometry_msgs/PoseStamped` | |
| `/qr/estimate/path`, `/qr/truth/path` | `nav_msgs/Path` | the last 30 s, at 2 Hz, for the live view |
| `/qr/setpoint`, `/qr/reference` | `geometry_msgs/PointStamped` | where the controller flies (relative to home), and the reference in the world |
| `/qr/error` | `geometry_msgs/Vector3Stamped` | estimate − truth |
| `/qr/sigma` | `geometry_msgs/Vector3Stamped` | position 1σ |
| `/qr/bias/gyro`, `/qr/bias/accel` | `geometry_msgs/Vector3Stamped` | in `base_link` |
| `/qr/motors` | `std_msgs/Float32MultiArray` | rotor commands, FL FR RR RL |
| `/qr/markers` | `visualization_msgs/MarkerArray` | the vehicle (arms; front rotors orange), and the 3σ position ellipsoid |
| `/diagnostics` | `diagnostic_msgs/DiagnosticArray` | estimator state and σ, rejected measurements, step times; link rate, sequence gaps, undecodable datagrams |
| `/tf` | | `map → base_link` (estimate), `map → base_link_truth` |

`map` is ENU; `base_link` is FLU, as in [conventions.md](conventions.md).

**Recording.** A recording keeps everything except the two paths. They are the same data as the poses, and a path re-sent at every update grows a bag quadratically: the first version wrote 498 MB for one minute, now it's 10 MB.

## Run it
```bash
cd ros2_ws && colcon build --packages-select qr_ground && cd ..
source ros2_ws/install/setup.bash
ros2 launch qr_ground ground_station.launch.py            # node + foxglove_bridge on :8765
build/sim/qsim_telemetry --duration 120                     # a live source: the estimated figure-8
scripts/run_hil.sh -- --scenario hover_est --telemetry 127.0.0.1:14560   # or: the firmware in the loop
```
In Foxglove, open a connection to `ws://localhost:8765` and import the layout [`config/foxglove_layout.json`](../ros2_ws/src/qr_ground/config/foxglove_layout.json): a 3D view following `base_link`, error and σ plots, rotor commands and the diagnostics.

To record a flight and render the dashboard:
```bash
scripts/record_flight.sh build/bags/figure8 --sim --duration 60       # or --hil --scenario hover_est
python3 scripts/plot_bag_dashboard.py build/bags/figure8 dashboard.png
```
`record_flight.sh` stops the recorder with SIGTERM before the nodes. This rosbag2 ignores the SIGINT that `ros2 launch` relays to it, and SIGTERM makes it flush and close the bag.
