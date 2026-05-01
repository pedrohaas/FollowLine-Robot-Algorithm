# Autonomous Line-Following RC Car

## Project Overview

This project implements an advanced autonomous driving stack on a miniature robotics platform. The primary objective is to enable the robot to persistently follow a painted or taped line on the ground using purely visual feedback. The pipeline consumes raw camera frames, mathematically processes them to detect the line offset, and feeds this error vector into a PID-based closed-loop controller to govern dynamic steering angles and throttle attenuation.

Originally built as a broad sensor-fusion prototype, the codebase has been aggressively refactored to specialize strictly in high-speed visual line-following, dropping unused peripherals (like GNSS) to guarantee optimized embedded processing performance.

---

## 🔬 Theoretical Foundations

### 1. Computer Vision & Image Processing Pipeline (`camera_node.py`)

The camera localization node receives the generic RGB sequence published natively by the V4L2 drivers (`/image_raw`) and converts the unstructured data into a deterministic scalar representation of the line alignment error.

| Raw Camera View (`/image_raw`) | Masked & Processed View (`/camera/debug`) |
| :---: | :---: |
| ![Raw View](docs/assets/cv_raw_view.jpg) | ![Debug View](docs/assets/cv_debug_view.jpg) |

#### Steps for Binarization and Segmentation:
1. **Region of Interest (ROI) Truncation**:
   The upper 50% of the image typically represents background walls, horizons, or unrelated anomalies. To ignore them passively, a spatial cutoff restricts matrix parsing exclusively to the literal road envelope:
   $$ \text{ROI}_{y} \in \left[ \frac{H}{2}, H \right] $$
2. **HSV Thresholding (Color Translation)**:
   The bounded RGB matrix is projected into Hue-Saturation-Value (HSV) mapping to natively neutralize severe ambient illumination problems. The binarization threshold bounds:
   - High brightness (`V > 170`)
   - Null-to-low saturation (`S < 80`)
   - Any hue (since white lines lack native chrominance).
3. **Morphological Filtering Operators**:
   After creating the initial binary mask map, mathematical morphology guarantees continuous uniform shapes. 
   - A `cv2.MORPH_OPEN` pass removes superficial granular sensor noise.
   - A subsequent `cv2.MORPH_CLOSE` pass expands local boundaries, fusing separated line-fragments naturally formed by overhead reflections, ensuring only dense macro structures remain intact.
   
#### Centroid Extraction (Spatial Moments):
To quantify exactly where the "center of mass" of the isolated white line lies geographically in the 2D pixel space $\Omega$, standard integral statistical moments are continuously executed across the mask:
- **Area (Zeroth Moment)**: $\ \ m_{00} = \iint_\Omega \ I(x, y) \ dx \ dy$
- **Weightings**: $\ \ m_{10} = \iint_\Omega \ x \cdot I(x, y) \ dx \ dy \ \ \text{and} \ \ m_{01} = \iint_\Omega \ y \cdot I(x, y) \ dx \ dy$

Yielding the geometric Centroid $(C_x, C_y)$:
$$ C_x = \frac{m_{10}}{m_{00}} \quad ; \quad C_y = \frac{m_{01}}{m_{00}} $$

#### Normalized Latitudinal Error Publication:
The error term dynamically scales relative to internal image resolution offsets, emitting a float output symmetrically balanced around zero.
$$ e(t) = \frac{C_x - \frac{W}{2}}{\frac{W}{2}} $$
This implies $e(t) \in [-1, 1]$. Zero indicates a perfect bisection of the path axis. The scalar is subsequently logged via the standardized `std_msgs/Float32` packet format onto the `/line_error` topic.

<br>

### 2. Proportional-Derivative (PD) Tracking Feedback Loop (`linefollow_node.py`)

To steer efficiently tracking rapid geometric curves, normal scalar amplification leads to oscillating undamped limits. Hence a specialized variation of the classic Proportional-Integral-Derivative scheme regulates the motor outputs.

*Note: The **Integral (I)** term is intentionally discarded in favor of a pure PD arrangement. The vehicle’s constant forward translational momentum structurally counters prolonged static steady-state deviations typically handled by integrating over time. An Integral bound here would only trigger undesirable phase-lag "windup".*

#### The Steering Formulation (Angular Velocity $w_z$):
The error differential respects the relative temporal change rate relative to system clock interruptions (`dt`). 
$$ \omega_{z}(t) = - \left( K_p \cdot e(t) + K_d \cdot \frac{d\ e(t)}{dt} \right) $$
- **$K_p$ (Proportional Gain)** enforces aggressive snapping proportional to offset severity.
- **$K_d$ (Derivative Gain)** mitigates high-frequency whipping/oscillations dynamically dampening the maneuver rate if it overshoots the desired state artificially.

#### Dynamic Throttle Interleaving:
For kinematic safety, linear acceleration cannot remain completely orthogonal (blind) to angular maneuvering. We mathematically correlate steering limits to linear braking attenuation:
$$ v_x(t) = \max\left( v_{min}, \ v_{base} - \left( \frac{|\omega_z(t)|}{\omega_{max}} \right) \cdot (v_{base} - v_{min}) \right) $$

Any substantial lateral torque generated forces the robot iteratively down towards the `min_speed` safety threshold, mimicking natural slowing before an apex curve, returning smoothly to `base_speed` upon straightening.

<br>

### 3. System Architecture Paradigm (Conception ROS 2)

Following standard ROS 2 architectural practices, the software is rigorously decoupled into distinct functional layers avoiding fragile monolithic design patterns. This ensures deterministic communication contracts, strict Quality of Service (QoS), and graceful fault degradation.

#### Layered Architectural Decomposition
1. **Hardware Abstraction Layer (HAL)**: `v4l2_camera_node` and `motors_node.py` encapsulate the bare metal physical components (Video4Linux and I2C), exposing standard generic ROS data types without introducing business logic.
2. **Perception Layer**: `camera_node.py` strictly processes `/image_raw` arrays into structured semantic understanding (`/line_error`).
3. **Control & Arbitration Layer**: `linefollow_node.py` handles the pure inference tracking limits, while `arbiter_node.py` serves as the explicit command authority multiplexer, guaranteeing that autonomy and teleoperation never clash dynamically over `/cmd_vel`.
4. **Bringup & Integration**: Governed by the `voiture_bringup` package (`robot.launch.py`) and explicitly ordered by `voiture_start.sh`. The bringup strictly orchestrates the precise startup sequencing (Hardware $\rightarrow$ Perception $\rightarrow$ Control) to prevent lifecycle dependency crashes and uninitialized states.

#### Communication Contracts & QoS
The system leverages specific DDS limits conforming to real-time robotic transmission paradigms:
- **Continuous Perception Flows (`/image_raw`)**: Configured utilizing `Best Effort` reliability and a minimal history queue (e.g., `depth=5`). Discarding an out-of-date visual frame inherently prevents introducing backlog cache latency that would violently destabilize the fast PD iteration.
- **Actuator Commands (`/cmd_vel_auto`, `/cmd_vel_out`)**: Configured utilizing explicit `Reliable` QoS and short spatial depth to ensure that absolutely all vital steering intentions physically reach the isolated actuator board without being dropped.

![System Architecture](docs/assets/system_architecture.png)

#### Project Execution Pipeline
The autonomous behavior emerges from a strict sequence of sequential data transformations propagating through the ROS 2 node graph:

1. **Sensory Acquisition (`v4l2_camera_node`)**: The physical hardware rapidly captures RGB sequences and bridges them to the software realm natively via `/image_raw`.
2. **Perceptual Processing (`camera_node.py`)**: The raw frames are intercepted, ROI-truncated, and binarized using HSV thresholds isolating the structural track line. OpenCV computations extract spatial moments, yielding the normalized track offset mapped and published instantaneously to `/line_error`. A supplementary visual node (`image_saver_node.py`) passively subscribes to this pipeline to permanently log sequential debug footage to disk without injecting blocking latency into the control thread.
3. **Control Inference (`linefollow_node.py`)**: The PD controller subscribes exclusively to `/line_error`. Through temporal differentiation and proportional scaling, it calculates necessary rotational adjustments ($\omega_z$) seamlessly combined with adaptive dynamic velocity limits ($v_x$). The kinematic intention is wrapped in native `geometry_msgs/Twist` formatting and broadcast sequentially to `/cmd_vel_auto`.
4. **Command Arbitration (`arbiter_node.py`)**: Because hardware safety is paramount, direct access to the motor driver is strictly marshaled. The multiplexer evaluates both the autonomous volition (`/cmd_vel_auto`) and external human suppression signals (like a Bluetooth `/cmd_vel` joystick input). In the verified absence of a manual mandate, the arbiter peacefully forwards the autonomous steering vector downstream to `/cmd_vel_out`.
5. **Actuator Transduction (`motors_node.py`)**: The final execution node consumes `/cmd_vel_out`, interpolating the kinematic spatial representations (m/s, rad/s) into explicit differential PWM byte codes transmitted via the local I2C bus directly into the hardware motor H-bridges.

#### Fault Management & Degraded Modes
A crucial architectural paradigm is maintaining predictability during sensory failure or peripheral dropouts:
- **Loss of Perception Signal**: If `linefollow_node.py` detects an unexpected reception timeout (stale array from the camera), it executes an automatic degraded fallback by explicitly publishing a zeroed `/cmd_vel_auto` intention. This halts the vehicle instantly, actively preventing unguided acceleration crashes.
- **Safety Arbitration Override**: As noted in step 4, the `arbiter_node` maintains definitive authority. Since manual `/cmd_vel` overrides carry the utmost priority ranking, direct hardware joystick intervention completely severs the autonomous loop instantly.

---

## Prerequisites

- **OS/Container**: Ubuntu 22.04 / Linux Environment or Docker equivalent.
- **Framework**: ROS 2.
- **Python**: 3.10+

### Dependencies
Before running the data aggregation pipelines, guarantee that the target host or local workstation satisfies the generic Python requirements:
```bash
# General OS packages and vision modules
sudo apt update
sudo apt install python3-pil python3-opencv -y

# Specific Python analysis libraries
pip3 install pandas matplotlib pillow opencv-python mcap-ros2-support
```

## Installation & Usage

### 1. Build the ROS 2 Stack
Clone the repository and compile the internal packages leveraging the generic Colcon utility. Ensure you specify the target packages to build.

```bash
# Navigate to the workspace (or your cloned repository root)
cd ~/voiture2A-ros-main/

# Build using colcon
colcon build --symlink-install --packages-select voiture_localization voiture_bringup voiture_arbiter voiture2a_motors_driver
```

### 2. Sourcing & Environment
After the build is complete, you must set an appropriate domain id and source your configuration:
```bash
# Assuming the 'kilted' standard distribution profile is installed
source /opt/ros/kilted/setup.bash
export ROS_DOMAIN_ID=7
source install/setup.bash
```

### 3. Execution Options

**Option A: Manual Interactive Launch**
If logging locally via SSH:
```bash
ros2 launch voiture_bringup robot.launch.py
```

**Option B: Automated Service Mode**
For entirely headless track execution, start the custom service daemon which triggers the core launch stack and data recorder simultaneously:
```bash
sudo systemctl enable voiture.service
sudo systemctl start voiture.service
```

*Note: Cleanly halt the robot execution to finalize MCAP data storage integrity before powering off the host:*
```bash
sudo systemctl stop voiture.service
```

## Useful Commands

The system operation requires handling data exports and systemctl interactions. Here's a brief command reference list:

| Command | Action |
| ------------- |:-------------:|
| `sudo systemctl status voiture.service` | Verify if the autonomous stack is actively running. |
| `journalctl -u voiture.service -f` | Tail operational logs of the background daemon live. |
| `bash ~/voiture_start.sh` | Run the raw autostart testing script manually. |
| `ros2 topic list` | Interactively inspect all active message channels. |
| `python3 data_processor.py` | Automatically extract and render all visual outputs from the latest run. | 

sudo systemctl stop voiture.service

## Results

After completing test runs on the track, the recorded `data/` directory accumulates visual frames and SQLite3 / MCAP ROS telemetry bags.

By executing the automated aggregator script `data_processor.py` at the project root, a dedicated `/outputs` directory is populated with professional performance diagnostics:

- **camera_raw.mp4**: Original view reconstructed from sequential hardware snapshots.
- **camera_debug.mp4**: Post-processed view superimposing the detected CV extraction vectors on top of the raw feed.
- **performance_plot.png**: An analytical Matplotlib graph matching continuous telemetry, showcasing real-time deviations in tracking error plotted securely against automated executed PID control limits.
