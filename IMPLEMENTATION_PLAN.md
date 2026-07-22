# SemOpenVoc-Nav on Unitree G1 — Docker Implementation Plan
### Hardware: Dex3 grippers · No waist motor · Head camera · Head lidar (Livox MID360)

---

## ⚠️ Robot Debug Mode
> **Required before any software control.** The locomotion controller must be bypassed to allow direct arm/joint commands from this stack. All phases below assume the robot is already in debug mode.

*Bypass the locomotion controller to take direct arm control.*

1. **Suspend Robot:** Ensure it is in the harness.
2. **Damping Mode:** Press `L1 + A` (Robot goes limp).
3. **Debug Mode:** Press `L2 + R2` (Triggers simultaneously).
4. **Verification:**
   - Press `L2 + A`.
   - ✅ **Success:** Robot moves to a preset "diagnostic" pose.
   - ❌ **Fail:** No movement. Re-press `L2 + R2`.
   - Press L2+ B for putting the arms back down and 
   - Press 'L2 + R2' for rentreing into debug mode

---

## Table of Contents
1. [Prerequisites](#prerequisites)
2. [Repository Layout](#repository-layout)
3. [Docker Architecture](#docker-architecture)
4. [Phase 0 — Clone and Build](#phase-0--clone-and-build)
5. [Phase 1 — Sensor Pre-Checks](#phase-1--sensor-pre-checks)
6. [Phase 2 — Code Modifications](#phase-2--code-modifications)
7. [Phase 3 — Container Configuration](#phase-3--container-configuration)
8. [Phase 4 — Incremental Integration Tests](#phase-4--incremental-integration-tests)
9. [Phase 5 — Semantic Map Building](#phase-5--semantic-map-building)
10. [Phase 6 — Full System Integration](#phase-6--full-system-integration)
11. [Reference: Compose Profiles](#reference-compose-profiles)
12. [Reference: Environment Variables](#reference-environment-variables)
13. [Troubleshooting](#troubleshooting)

---

## Prerequisites

| Item | Version | Notes |
|------|---------|-------|
| Ubuntu | 24.04 LTS | Host OS |
| Docker Engine | ≥ 26.0 | `docker.io` or Docker CE |
| Docker Compose | ≥ 2.24 (v2) | Use `docker compose` not `docker-compose` |
| NVIDIA Container Toolkit | latest | Only needed if SAM3 server runs locally |
| unitree_ros2 SDK | per Unitree docs | Must be installed on host; shared into containers |
| Git | any | — |

**Install Docker on Ubuntu 24.04:**
```bash
curl -fsSL https://get.docker.com | sh
sudo usermod -aG docker $USER
newgrp docker
```

**Install NVIDIA Container Toolkit (if SAM3 runs locally):**
```bash
distribution=$(. /etc/os-release && echo $ID$VERSION_ID)
curl -s -L https://nvidia.github.io/nvidia-docker/gpgkey | sudo gpg --dearmor \
    -o /usr/share/keyrings/nvidia-docker-keyring.gpg
curl -s -L https://nvidia.github.io/nvidia-docker/$distribution/nvidia-docker.list | \
    sudo tee /etc/apt/sources.list.d/nvidia-docker.list
sudo apt-get update && sudo apt-get install -y nvidia-container-toolkit
sudo nvidia-ctk runtime configure --runtime=docker
sudo systemctl restart docker
```

---

## Repository Layout

After setup your workspace will look like this:

```
~/ws/winter/
├── src/
│   └── SemOpenVoc-Nav/           ← cloned project
│       ├── docker/               ← Docker files (this folder)
│       │   ├── Dockerfile.base
│       │   ├── Dockerfile.robot
│       │   ├── Dockerfile.perception
│       │   ├── Dockerfile.nav
│       │   ├── Dockerfile.bridge
│       │   ├── Dockerfile.audio
│       │   ├── Dockerfile.sam3
│       │   ├── docker-compose.yml
│       │   ├── cyclone_robot.xml
│       │   └── fastdds_perception.xml
│       ├── g1_bringup/
│       ├── g1_bridge/
│       ├── g1_semantic_nav/
│       └── g1_audio/
└── livox_ros_driver2/            ← pulled by vcs import
```

---

## Docker Architecture

```
┌─────────────────────────────── Host: --network host ─────────────────────────────────┐
│                                                                                        │
│  ┌──────────────────────┐          ┌────────────────────────────────────────────────┐ │
│  │   DOMAIN 0           │          │   DOMAIN 1                                     │ │
│  │   CycloneDDS         │          │   FastDDS                                      │ │
│  │                      │          │                                                │ │
│  │  ┌───────────────┐   │          │  ┌──────────────┐   ┌──────────────────────┐  │ │
│  │  │  g1_robot     │   │          │  │ g1_perception│   │ g1_nav               │  │ │
│  │  │  jsPublisher  │   │          │  │ Livox driver │   │ Nav2 (MPPI)          │  │ │
│  │  │  robot_state_ │   │          │  │ RTABMap SLAM │   │ nav_goal_server      │  │ │
│  │  │  publisher    │   │          │  │ IMU filter   │   │ semantic_viz         │  │ │
│  │  └───────────────┘   │          │  └──────────────┘   └──────────────────────┘  │ │
│  │                      │          │                                                │ │
│  │  ┌───────────────┐   │          │                                                │ │
│  │  │  g1_audio     │   │          └────────────────────────────────────────────────┘ │
│  │  │  voice_query  │   │                             ↑                               │
│  │  │  Whisper STT  │   │          ┌──────────────────┴─────────────────────────────┐ │
│  │  │  TTS callback │   │          │  g1_bridge                                     │ │
│  │  └───────────────┘   │          │  domain_bridge node                            │ │
│  │         ↑↓           │◄────────►│  forwards:  joint_states, tf, tf_static,       │ │
│  │   192.168.123.x      │          │             robot_description, query (0→1)     │ │
│  │   (G1 subnet)        │          │             cmd_vel, tts  (1→0)                │ │
│  └──────────────────────┘          └────────────────────────────────────────────────┘ │
│                                                                                        │
│  ┌──────────────────────────────────────────────────────────────────────────────────┐ │
│  │  g1_sam3  (optional, GPU)  — FastAPI :8000 — SAM3 segmentation server           │ │
│  └──────────────────────────────────────────────────────────────────────────────────┘ │
└────────────────────────────────────────────────────────────────────────────────────────┘
```

**Why `--network host`?**
- ROS 2 DDS uses UDP multicast for node discovery; Docker bridge networks block multicast by default.
- The Livox MID360 streams lidar data as UDP broadcast which must reach the container.
- The G1's mic streams raw PCM over UDP multicast (`239.168.123.161:5555`); this also requires host networking.
- `--network host` eliminates all of these issues with zero additional config.

---

## Phase 0 — Clone and Build

### 0.1 Clone the project
```bash
mkdir -p ~/ws/winter/src && cd ~/ws/winter/src
git clone https://github.com/kjyothiswaroop/WinterProject.git SemOpenVoc-Nav
cd SemOpenVoc-Nav

# Pull livox_ros_driver2 into the workspace
vcs import ../../ < deps.repos
```

### 0.2 Allow X11 connections from Docker (for RViz)
```bash
# Run this on your host once per session
xhost +local:docker
```

Add to your `~/.bashrc` so it persists across sessions:
```bash
echo "xhost +local:docker > /dev/null" >> ~/.bashrc
```

### 0.3 Find your IP on the robot subnet

The G1 network is `192.168.123.x`. Your machine must be on this subnet (via Ethernet to the G1 or the G1's WiFi). Find your IP:
```bash
ip addr show | grep "192.168.123"
# Example output: inet 192.168.123.5/24 brd 192.168.123.255
```
**Record this IP** — you will use it in Phase 3.3 and whenever starting the audio container.

### 0.4 Create a `.env` file for Compose variables
```bash
cd ~/ws/winter/src/SemOpenVoc-Nav/docker
cat > .env << 'EOF'
# Your machine's IP on the 192.168.123.x robot subnet
LOCAL_IP=192.168.123.100

# SAM3 server URL (use 127.0.0.1 if running sam3 container locally)
SAM3_URL=http://127.0.0.1:8000

# Navigation modes (change at runtime)
LOCALIZATION=false
SEMANTIC=false
SEMANTIC_MAP=/root/.ros/semantic_map.json
USE_LOCALIZATION=False
EOF
```

### 0.5 Build all images
```bash
cd ~/ws/winter/src/SemOpenVoc-Nav/docker
docker compose --profile _base_only --profile full --profile semantic build
```

This builds `g1_auto_nav_base:latest` first, then each service image layers on top. Expect 15–30 minutes on first build (CLIP model, PyTorch, ROS packages).

**Verify images were created:**
```bash
docker images | grep g1
```
You should see images for: `g1_robot`, `g1_perception`, `g1_nav`, `g1_bridge`, `g1_audio`, `g1_sam3`.

---

## Phase 1 — Sensor Pre-Checks

> **Do not proceed past Phase 1 until every check in the sign-off table passes.**  
> All checks run inside a temporary container with host networking.

Set this helper alias for convenience:
```bash
alias g1docker='docker run --rm -it --network host --privileged \
  -e DISPLAY=$DISPLAY \
  -v /tmp/.X11-unix:/tmp/.X11-unix \
  -v ros_data:/root/.ros \
  -e RMW_IMPLEMENTATION=rmw_cyclonedds_cpp \
  -e ROS_DOMAIN_ID=0 \
  g1_auto_nav_base:latest bash'
```

---

### 1.1 Lidar Check

First start the robot startup stack (Domain 0). Preferred in this project: Docker compose:
```bash
cd ~/ws/winter/src/SemOpenVoc-Nav/docker
docker compose --profile robot up robot
```

If you have a fully built host ROS workspace and Unitree SDK installed, host-native also works:
```bash
cd ~/ws/winter/src/SemOpenVoc-Nav
./domain0.sh ros2 launch g1_bridge g1_startup.launch
```

Then in a second terminal:
```bash
g1docker
# Inside container:
source /opt/ros/kilted/setup.bash
ros2 topic hz /livox/lidar
# Expected: 10–20 Hz
ros2 topic echo /livox/lidar --once --no-arr
# Expected: filled header, non-empty data
```

> `softrobot` is **not** expected inside `g1docker`. If you want locomotion teleop, run `./loco.sh` on the host in a separate terminal.

In a second terminal with RViz:
```bash
g1docker
rviz2    # Add PointCloud2 on /livox/lidar
```
**Pass:** Non-empty 3D point cloud of the room, consistent 10–20 Hz. `header.frame_id` = `livox_frame` or `mid360_link` — **note this value**.

---

### 1.2 IMU Check
```bash
# Inside g1docker container:
ros2 topic hz /livox/imu
# Expected: ~200 Hz

ros2 topic echo /livox/imu --once
```
Physically tilt the robot forward; `linear_acceleration.x` should change sign.

**Pass:** ~200 Hz, non-zero angular velocity and linear acceleration that respond to physical tilting.

---

### 1.3 Head Camera — RGB Check
```bash
# Inside g1docker container (may need ROS_DOMAIN_ID and driver running):
ros2 topic list | grep camera
ros2 topic hz /camera/color/image_raw
# Expected: 30 Hz
ros2 topic echo /camera/color/image_raw --once --no-arr
# Note: header.frame_id (e.g. "camera_color_optical_frame")
```

**Pass:** 30 Hz, `encoding` = `rgb8` or `bgr8`, correct resolution.  
**Record:** exact topic name prefix + `header.frame_id`.

---

### 1.4 Head Camera — Depth Check
```bash
ros2 topic hz /camera/aligned_depth_to_color/image_raw
# Expected: 30 Hz

ros2 topic echo /camera/aligned_depth_to_color/image_raw --once --no-arr
```
**Pass:** 30 Hz, same resolution as RGB, `encoding` = `16UC1`, frame_id matches color frame.

---

### 1.5 Camera Intrinsics Check
```bash
ros2 topic echo /camera/color/camera_info --once
```
Write down and save these values — you will need them if the SAM3 back-projection uses hardcoded intrinsics:

| Parameter | Field in message | Example value |
|-----------|-----------------|---------------|
| fx | `K[0]` | 612.5 |
| fy | `K[4]` | 612.5 |
| cx | `K[2]` | 320.0 |
| cy | `K[5]` | 240.0 |
| width | `width` | 640 |
| height | `height` | 480 |
| frame_id | `header.frame_id` | `camera_color_optical_frame` |

**Pass:** K matrix is not all zeros or identity.

---

### 1.6 Joint States Check

With the G1 SDK running on Domain 0:
```bash
ros2 topic echo /lowstate --once --no-arr
```
Count the length of `motor_state`. For a G1 **without** waist motors (Dex3 variant) you will typically see **23 or 26 entries**.

**Record the exact count** — you need this for the `jsPublisher.py` fix in Phase 2.3.

**Pass:** `motor_state` array is non-empty and populated with non-zero joint positions when you move a limb.

---

### 1.7 Microphone Hardware Check — Packet Reception

The G1 mic streams PCM over UDP multicast. Test packet arrival directly:

```bash
# On your host machine (not inside Docker — needs direct network stack access)
python3 << 'EOF'
import socket, struct

MULTICAST_GROUP = "239.168.123.161"
MULTICAST_PORT  = 5555
PACKET_SIZE     = 1024

sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM, socket.IPPROTO_UDP)
sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
sock.settimeout(5.0)
sock.bind(("", MULTICAST_PORT))

# Replace with YOUR IP from Phase 0.3
LOCAL_IP = "192.168.123.100"
mreq = struct.pack("4s4s", socket.inet_aton(MULTICAST_GROUP), socket.inet_aton(LOCAL_IP))
sock.setsockopt(socket.IPPROTO_IP, socket.IP_ADD_MEMBERSHIP, mreq)

print("Waiting for mic packets for 3 seconds...")
count = 0
try:
    while True:
        data, addr = sock.recvfrom(PACKET_SIZE)
        count += 1
        if count == 1:
            print(f"  First packet received from {addr}, size={len(data)}")
except socket.timeout:
    pass
sock.close()
print(f"Received {count} packets (expected ~93 for 3s)")
EOF
```

If you receive **0 packets**, activate the mic mode first:
```bash
# Inside g1docker (Domain 0):
ros2 topic pub /api/voice/request unitree_api/msg/Request \
  '{"header": {"identity": {"api_id": 1008}}, "parameter": "{\"mode\": 1}"}' \
  --once
```
Then re-run the packet check.

**Pass:** ≥ 80 packets received in 3 seconds (some drop is acceptable).

---

### 1.8 Microphone Audio Quality Check — Record and Play Back
```bash
python3 << 'EOF'
import socket, struct, wave, subprocess

MULTICAST_GROUP = "239.168.123.161"
MULTICAST_PORT  = 5555
PACKET_SIZE     = 1024
LOCAL_IP        = "192.168.123.100"

sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM, socket.IPPROTO_UDP)
sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
sock.bind(("", MULTICAST_PORT))
mreq = struct.pack("4s4s", socket.inet_aton(MULTICAST_GROUP), socket.inet_aton(LOCAL_IP))
sock.setsockopt(socket.IPPROTO_IP, socket.IP_ADD_MEMBERSHIP, mreq)

print("SPEAK NOW — recording 5 seconds...")
chunks = [sock.recvfrom(PACKET_SIZE)[0] for _ in range(156)]
sock.close()

with wave.open("/tmp/mic_check.wav", "wb") as wf:
    wf.setnchannels(1); wf.setsampwidth(2); wf.setframerate(16000)
    wf.writeframes(b"".join(chunks))

print("Playing back...")
subprocess.run(["aplay", "/tmp/mic_check.wav"])
EOF
```
**Pass:** You can clearly hear your own voice. No excessive static, clipping, or silence.

---

### 1.9 Whisper Transcription Check
```bash
python3 << 'EOF'
from faster_whisper import WhisperModel
model = WhisperModel("base", device="cpu", compute_type="int8")
segments, info = model.transcribe("/tmp/mic_check.wav")
text = " ".join(s.text for s in segments).strip()
print(f"Detected language: {info.language} ({info.language_probability:.0%})")
print(f"Transcription:     '{text}'")
EOF
```
Run this on the host or inside a `g1_auto_nav_base` container that has access to `/tmp/mic_check.wav`.

**Pass:** Output is recognisable as what you said. Doesn't need perfect accuracy at this stage.

---

### 1.10 Robot TTS Output Check

Inside a `g1docker` container on Domain 0 with the bridge *not yet running* (direct test):
```bash
ros2 topic pub /api/voice/request unitree_api/msg/Request \
  '{"header": {"identity": {"api_id": 1001}}, "parameter": "{\"index\": 0, \"text\": \"Sensor check complete.\", \"speaker_id\": 1}"}' \
  --once
```
**Pass:** Robot speaks "Sensor check complete." within 2 seconds.

---

### 1.11 Domain Bridge Pre-Check

Verify that the bridge itself can start cleanly (before touching any code):
```bash
# T1 — Domain 0 robot startup
docker run --rm -it --network host --privileged \
  -e RMW_IMPLEMENTATION=rmw_cyclonedds_cpp -e ROS_DOMAIN_ID=0 \
  -v ros_data:/root/.ros \
  g1_auto_nav_base:latest bash -c \
  "source /opt/ros/kilted/setup.bash && \
   source /ws/winter/install/setup.bash && \
   ros2 launch g1_bridge g1_startup.launch"

# T2 — Bridge
docker run --rm -it --network host --privileged \
  -e RMW_IMPLEMENTATION=rmw_cyclonedds_cpp \
  -v ros_data:/root/.ros \
  g1_auto_nav_base:latest bash -c \
  "source /opt/ros/kilted/setup.bash && \
   source /ws/winter/install/setup.bash && \
   ros2 launch g1_bridge g1_domain_bridge.launch.xml"

# T3 — Verify topics are bridged (Domain 1 side)
docker run --rm -it --network host \
  -e RMW_IMPLEMENTATION=rmw_fastrtps_cpp -e ROS_DOMAIN_ID=1 \
  g1_auto_nav_base:latest bash -c \
  "source /opt/ros/kilted/setup.bash && ros2 topic list | grep -E 'joint|tf|cmd_vel'"
```
**Pass:** You see `joint_states`, `/tf`, `/tf_static` on Domain 1.

---

### Phase 1 Sign-off Checklist

Complete this table before proceeding. Do not guess — run every check.

| # | Check | Expected Result | Status |
|---|-------|-----------------|--------|
| 1.1 | Lidar `/livox/lidar` | 10–20 Hz, non-empty PointCloud2 | ☐ |
| 1.2 | IMU `/livox/imu` | ~200 Hz, reacts to tilt | ☐ |
| 1.3 | Head camera RGB | 30 Hz, color frame_id noted | ☐ |
| 1.4 | Head camera depth | 30 Hz, aligned depth | ☐ |
| 1.5 | Camera intrinsics | K matrix populated, values recorded | ☐ |
| 1.6 | LowState motor count | Exact count recorded | ☐ |
| 1.7 | Mic UDP packets | ≥ 80 packets / 3 s | ☐ |
| 1.8 | Mic audio quality | Voice clearly audible on playback | ☐ |
| 1.9 | Whisper transcription | Speech recognised | ☐ |
| 1.10 | TTS output | Robot speaks on command | ☐ |
| 1.11 | Domain bridge | joint_states, tf visible on Domain 1 | ☐ |
| — | Your robot subnet IP noted | `192.168.123.___` | ☐ |

---

## Phase 2 — Code Modifications

Apply all code changes on the **host** inside `~/ws/winter/src/SemOpenVoc-Nav/`. Changes become available in containers automatically via the bind-mount build context.

---

### 2.1 Fix bridge_config.yaml typo

**File:** `g1_bridge/config/bridge_config.yaml`

```yaml
# BEFORE
robot_desciption:        # ← typo ('r' missing)
  type: std_msgs/msg/String

# AFTER
robot_description:
  type: std_msgs/msg/String
```

---

### 2.2 Fix URDF — waist joints → fixed

**File:** `g1_bringup/urdf/g1_29dof.urdf`

Find all three waist joints and change `type="revolute"` to `type="fixed"`, removing their `<axis>`, `<limit>`, and `<dynamics>` children. Keep only `<parent>`, `<child>`, and `<origin>`:

```xml
<!-- BEFORE -->
<joint name="waist_yaw_joint" type="revolute">
  <parent link="pelvis"/>
  <child link="waist_yaw_link"/>
  <origin xyz="..." rpy="..."/>
  <axis xyz="0 0 1"/>
  <limit lower="-2.618" upper="2.618" effort="88" velocity="32"/>
  <dynamics damping="0" friction="0"/>
</joint>

<!-- AFTER -->
<joint name="waist_yaw_joint" type="fixed">
  <parent link="pelvis"/>
  <child link="waist_yaw_link"/>
  <origin xyz="..." rpy="..."/>
</joint>
```

Repeat for `waist_roll_joint` and `waist_pitch_joint`.

---

### 2.3 Fix URDF — head camera TF

The project assumed the camera was at the pelvis. Your camera is at the head. Find or remove the existing pelvis camera static transform, and add one from `head_link` to your camera link.

Measure the physical offset of the camera from the head joint (or obtain from the Unitree URDF for your variant). A typical forehead mount is approximately:

```xml
<!-- Add to g1_bringup/urdf/g1_29dof.urdf or to g1_startup.launch as a
     static_transform_publisher node. Measure your actual offsets. -->
<joint name="head_camera_joint" type="fixed">
  <parent link="head_link"/>
  <child link="camera_link"/>
  <origin xyz="0.05 0.0 0.05" rpy="0 0 0"/>
  <!-- xyz: ~5cm forward, 0 lateral, 5cm up from head_link origin -->
  <!-- Adjust after measuring your physical mount -->
</joint>
```

**Verify URDF is valid after any edit:**
```bash
docker run --rm \
  -v ~/ws/winter/src/SemOpenVoc-Nav:/ws \
  g1_auto_nav_base:latest bash -c \
  "source /opt/ros/kilted/setup.bash && \
   xacro /ws/g1_bringup/urdf/g1_29dof.urdf > /tmp/check.urdf && \
   check_urdf /tmp/check.urdf"
```
**Pass:** `Successfully Parsed ... No errors ...` and a connected chain from `base_link` to `camera_link`.

---

### 2.4 Fix jsPublisher.py — remove waist joints and debug log

**File:** `g1_bridge/g1_bridge/jsPublisher.py`

```python
# 1. Remove these 3 entries from self.joint_names:
#    "waist_yaw_joint", "waist_roll_joint", "waist_pitch_joint"

# 2. Update motor slice to your actual count from check 1.6:
positions = [m.q for m in msg.motor_state[:26]]  # replace 26 with your count

# 3. Remove the debug log line inside callback():
# self.get_logger().info("AM I HERE")   ← delete this line
```

---

### 2.5 Fix nav_goal_server.py — CLIP threshold inconsistency

**File:** `g1_semantic_nav/g1_semantic_nav/nav_goal_server.py`

```python
# BEFORE
self.declare_parameter('clip_threshold', 0.83)

# AFTER
self.declare_parameter('clip_threshold', 0.70)
```

---

### 2.6 Fix nav_goal_server.py — parameterise approach offset

**File:** `g1_semantic_nav/g1_semantic_nav/nav_goal_server.py`

```python
# In __init__, alongside other declare_parameter calls:
self.declare_parameter('approach_offset', 1.0)
self.approach_offset = self.get_parameter('approach_offset').value

# In _make_pose():
# BEFORE
pose.pose.position.x = centroid[0] - 1.0
# AFTER
pose.pose.position.x = centroid[0] - self.approach_offset
```

---

### 2.7 Fix voice_query.py — parameterise local IP and remove blocking sleep

**File:** `g1_audio/g1_audio/voice_query.py`

```python
# ── In __init__ ───────────────────────────────────────────────────────

# Add parameter declaration alongside recording_duration:
self.declare_parameter("local_ip", "192.168.123.220")
self._local_ip = self.get_parameter("local_ip").get_parameter_value().string_value

# Replace the blocking sleep + direct mic init call:
# BEFORE
import time; time.sleep(0.5)
self._set_mic_mode(1)

# AFTER
self._mic_init_timer = self.create_timer(0.5, self._on_mic_init)

# ── Add new method ────────────────────────────────────────────────────

def _on_mic_init(self):
    self._set_mic_mode(1)
    self._mic_init_timer.cancel()

# ── In record() ───────────────────────────────────────────────────────

# BEFORE
mreq = struct.pack("4s4s",
    socket.inet_aton(MULTICAST_GROUP),
    socket.inet_aton("192.168.123.220"))

# AFTER
mreq = struct.pack("4s4s",
    socket.inet_aton(MULTICAST_GROUP),
    socket.inet_aton(self._local_ip))
```

---

### 2.8 Update camera launch file remaps

**File:** `g1_bridge/launch/g1_slam_icp.launch.xml`

Replace the pelvis camera topic remaps with your head camera topics (using the exact names recorded in checks 1.3–1.5). If your camera uses the same default topic names (`/camera/...`), this section requires no change — only update `output_frame` for `depthimage_to_laserscan`:

```xml
<!-- Update depthimage_to_laserscan output_frame to your camera frame -->
<node pkg="depthimage_to_laserscan" exec="depthimage_to_laserscan_node"
      name="depthimage_to_laserscan" output="screen">
    <param name="scan_height"  value="20"/>      <!-- increased for head-height camera -->
    <param name="scan_time"    value="0.033"/>
    <param name="range_min"    value="0.5"/>      <!-- increased to avoid floor hits -->
    <param name="range_max"    value="4.0"/>
    <param name="output_frame" value="camera_color_optical_frame"/>  <!-- your frame_id from 1.3 -->
    <remap from="depth"             to="/camera/aligned_depth_to_color/image_raw"/>
    <remap from="depth_camera_info" to="/camera/color/camera_info"/>
    <remap from="scan"              to="/camera_scan"/>
</node>

<!-- Update pointcloud_to_laserscan height window for head-mounted lidar -->
<node pkg="pointcloud_to_laserscan" exec="pointcloud_to_laserscan_node"
      name="pointcloud_to_laserscan" output="screen">
    <param name="min_height" value="-1.3"/>  <!-- ~robot height below lidar -->
    <param name="max_height" value="0.3"/>
    <param name="range_min"  value="0.4"/>
    <param name="range_max"  value="10.0"/>
    <param name="target_frame" value="base_link"/>
    <remap from="cloud_in" to="/livox/lidar"/>
</node>
```

---

### 2.9 Rebuild images after all code changes
```bash
cd ~/ws/winter/src/SemOpenVoc-Nav/docker
docker compose --profile full build --no-cache robot perception nav bridge audio
```

---

## Phase 3 — Container Configuration

### 3.1 Update .env with your actual values
```bash
cd ~/ws/winter/src/SemOpenVoc-Nav/docker
# Edit .env — fill in every value:
nano .env
```

Values to confirm:
- `LOCAL_IP` — your `192.168.123.x` IP from Phase 0.3
- `SAM3_URL` — `http://127.0.0.1:8000` if GPU is local, or `http://<GPU_machine_IP>:8000`

### 3.2 Mount DDS configs into containers

Add the DDS XML volume mounts and env vars to your `docker-compose.yml` for the robot and perception services:

```yaml
# In the robot service:
volumes:
  - ./cyclone_robot.xml:/cyclone.xml
environment:
  - CYCLONEDDS_URI=file:///cyclone.xml

# In the perception service:
volumes:
  - ./fastdds_perception.xml:/fastdds.xml
environment:
  - FASTRTPS_DEFAULT_PROFILES_FILE=/fastdds.xml
```

This restricts each DDS implementation to its own subnet and prevents discovery storms.

### 3.3 Dex3 URDF integration

Check if Unitree provides the Dex3 URDF in your SDK installation:
```bash
find /opt /usr ~/ws -name "*dex3*" -o -name "*dex_3*" 2>/dev/null | head -20
```

If found, copy the Dex3 URDF/meshes into `g1_bringup/` and replace the hand joint definitions in `g1_29dof.urdf`. If not found, leave the existing wrist joints as-is — navigation does not depend on finger TF, and you can add Dex3 TF in a later iteration.

---

## Phase 4 — Incremental Integration Tests

Test each layer independently in Docker before running the full stack. Run each test in separate terminal windows.

---

### 4.1 TF Tree Verification

```bash
# T1 — Robot container
docker compose up robot

# T2 — Verify TF on Domain 0
docker run --rm -it --network host \
  -e RMW_IMPLEMENTATION=rmw_cyclonedds_cpp -e ROS_DOMAIN_ID=0 \
  -v /tmp/.X11-unix:/tmp/.X11-unix -e DISPLAY=$DISPLAY \
  g1_auto_nav_base:latest bash -c \
  "source /opt/ros/kilted/setup.bash && \
   source /ws/winter/install/setup.bash && \
   ros2 run tf2_tools view_frames && evince frames.pdf"
```

**Pass criteria:**
- Complete connected TF tree in the PDF: `map → odom → base_link → ... → head_link → camera_link`
- Waist joints appear as **fixed** (no spinners in the tree viz)
- Exactly 26 (or your confirmed count) moving joints listed
- No orphan frames or "extrapolation" warnings in the terminal

---

### 4.2 SLAM Test (Mapping Mode)

```bash
# T1
docker compose up robot

# T2
docker compose up perception

# T3
docker compose up bridge

# T4 — RViz monitoring (Domain 1)
docker run --rm -it --network host --privileged \
  -e RMW_IMPLEMENTATION=rmw_fastrtps_cpp -e ROS_DOMAIN_ID=1 \
  -e DISPLAY=$DISPLAY -v /tmp/.X11-unix:/tmp/.X11-unix \
  g1_auto_nav_base:latest bash -c \
  "source /opt/ros/kilted/setup.bash && rviz2"
```

In RViz add:
- `OccupancyGrid` on `/map`
- `PointCloud2` on `/rtabmap/cloud_map`
- `LaserScan` on `/scan` (lidar)
- `LaserScan` on `/camera_scan` (depth-derived) — different colour
- `TF` frame tree

Teleop the robot:
```bash
# T5 — Teleoperation (on host)
docker run --rm -it --network host \
  -e RMW_IMPLEMENTATION=rmw_cyclonedds_cpp -e ROS_DOMAIN_ID=0 \
  g1_auto_nav_base:latest bash -c \
  "source /opt/ros/kilted/setup.bash && \
   source /ws/winter/install/setup.bash && \
   ros2 run g1_loco_interface keyboard_control"
```

**Pass criteria:**
- `/map` grows as you navigate — 2D occupancy grid fills in
- `/rtabmap/cloud_map` shows a coloured 3D reconstruction of the room
- Both `/scan` and `/camera_scan` are visible and show obstacles
- No TF errors in any terminal
- RTABMap reports loop closures when revisiting areas

---

### 4.3 Costmap Tuning

With the SLAM stack and Nav2 running together:
```bash
docker compose up robot perception bridge nav
```

In RViz (Domain 1) add:
- `Map` → `/local_costmap/costmap`
- `Map` → `/global_costmap/costmap`

Look for false-positive obstacles from the depth scan:
- **Floor hits** (head camera looking down at floor): increase `range_min` in `depthimage_to_laserscan` from `0.5` to `0.8`, rebuild perception image
- **Ceiling hits** (camera looking up): these should be filtered by `range_max=4.0`
- **Missing low obstacles** (lidar sweeps over them): reduce `min_height` in `pointcloud_to_laserscan` further (e.g. `-1.5`)

Iterate `range_min`, `scan_height`, and `min_height` until:
- Real obstacles appear in both costmaps
- No persistent phantom obstacles from floor/ceiling
- Document final values in `g1_bridge/launch/g1_slam_icp.launch.xml`

---

### 4.4 Nav2 Navigation Test

With the map saved and localization mode enabled:
```bash
# Rebuild perception with localization enabled
LOCALIZATION=true docker compose up robot perception bridge nav
```

In RViz, set 3 "2D Nav Goal" targets that require navigating around obstacles.

**Pass criteria:**
- Robot reaches all 3 goals without colliding
- MPPI controller produces smooth paths
- Collision monitor interrupts motion when you place an object in the robot's path
- `cmd_vel` flows from Domain 1 → Domain 0 → robot (verify with `ros2 topic hz /cmd_vel` on Domain 0)

---

### 4.5 Voice Pipeline Test (isolated)

Test the audio pipeline completely independently of navigation:
```bash
# T1 — Robot startup (required for Unitree API topics)
docker compose up robot

# T2 — Bridge
docker compose up bridge

# T3 — Audio container
LOCAL_IP=192.168.123.100 docker compose up audio

# T4 — Monitor query output on Domain 1
docker run --rm -it --network host \
  -e RMW_IMPLEMENTATION=rmw_fastrtps_cpp -e ROS_DOMAIN_ID=1 \
  g1_auto_nav_base:latest bash -c \
  "source /opt/ros/kilted/setup.bash && \
   ros2 topic echo /semantic_nav/query"

# T5 — Trigger voice recording on Domain 0
docker run --rm -it --network host \
  -e RMW_IMPLEMENTATION=rmw_cyclonedds_cpp -e ROS_DOMAIN_ID=0 \
  g1_auto_nav_base:latest bash -c \
  "source /opt/ros/kilted/setup.bash && \
   ros2 service call /voice_query std_srvs/srv/Trigger"
```

Speak a phrase when prompted. After ~10 seconds (Whisper inference on CPU):

**Pass criteria:**
- `/semantic_nav/query` on T4 receives the lowercase transcribed text
- Response message in T5 shows the transcription
- No socket errors in T3

---

### 4.6 TTS Round-Trip Test

With bridge running, manually inject a TTS message on Domain 1 and confirm the robot speaks it:
```bash
docker run --rm -it --network host \
  -e RMW_IMPLEMENTATION=rmw_fastrtps_cpp -e ROS_DOMAIN_ID=1 \
  g1_auto_nav_base:latest bash -c \
  "source /opt/ros/kilted/setup.bash && \
   ros2 topic pub /semantic_nav/tts std_msgs/String \
     \"data: 'Integration test complete.'\" --once"
```

**Pass criteria:** Robot speaks "Integration test complete." within 2 seconds.

---

## Phase 5 — Semantic Map Building

### 5.1 Configure objects of interest

Edit `g1_semantic_nav/config/params.yaml`:
```yaml
/** :
  ros__parameters:
    dbpath: /root/.ros/rtabmap.db        # inside container; maps to ros_data volume
    export_dir: /root/.ros
    server_url: http://YOUR_GPU_IP:8000  # from .env
    objects:
      - <object 1 in your environment>   # be descriptive, e.g. "red chair"
      - <object 2 in your environment>
      - <object 3 in your environment>
    debug: false
    semantic_json_path: /root/.ros/semantic_map.json
    clip_threshold: 0.70
```

### 5.2 Start the SAM3 server

**On your GPU machine** (local or remote):
```bash
cd ~/ws/winter/src/SemOpenVoc-Nav/docker

# If running locally:
docker compose --profile semantic up sam3

# If running on a remote machine, copy Dockerfile.sam3 and sam3_server.py there:
scp docker/Dockerfile.sam3 g1_semantic_nav/sam3_server.py user@gpu_machine:~/sam3/
ssh user@gpu_machine
cd ~/sam3 && docker build -f Dockerfile.sam3 -t g1_sam3 .
docker run --rm --gpus all -p 8000:8000 g1_sam3
```

Verify the server is ready:
```bash
# From your host machine:
curl -s http://YOUR_GPU_IP:8000/docs | grep -c "segment"
# Should return 1 (the /segment endpoint)

# Quick segment test:
curl -X POST http://YOUR_GPU_IP:8000/segment \
  -F "image=@/tmp/any_test_image.jpg" \
  -F "prompt=chair"
# Should return JSON with {"detections": [...]}
```

### 5.3 Do a full mapping session

Teleoperate the robot through the entire environment, making sure all objects of interest are clearly visible from multiple angles:
```bash
docker compose --profile mapping up
# robot + perception + bridge all start
# Teleop separately
```

Walk a complete circuit. When coverage is good, save and stop:
```bash
# Stop all containers — RTABMap auto-saves DB to ros_data volume (/root/.ros/)
docker compose down
```

Verify the database exists:
```bash
docker run --rm -v ros_data:/root/.ros g1_auto_nav_base:latest \
  ls -lh /root/.ros/rtabmap.db
# Expected: file exists, size > 0
```

### 5.4 Run the semantic pipeline

```bash
SAM3_URL=http://YOUR_GPU_IP:8000 docker compose --profile semantic up semantic_pipeline
```

Watch the Rich progress bars — one per object label, showing frame-by-frame SAM3 inference. When you see:
```
Saved 3 centroids to /root/.ros/semantic_map.json
```
Stop the container (`Ctrl+C`).

Inspect the result:
```bash
docker run --rm -v ros_data:/root/.ros g1_auto_nav_base:latest \
  cat /root/.ros/semantic_map.json
```
Example output:
```json
{
  "red chair": { "centroid": [2.341, 1.102, 0.621] },
  "whiteboard": { "centroid": [4.892, -0.553, 1.120] },
  ...
}
```

Verify centroids in RViz by running `semantic_viz` with the localization stack:
```bash
LOCALIZATION=true docker compose --profile nav up
# In RViz (Domain 1): add TF — you should see labelled frames at centroid positions
```

**Pass criteria:** Every configured object has a centroid that visually matches its real-world location on the map.

---

## Phase 6 — Full System Integration

### 6.1 Set environment for navigation with semantics
```bash
cat > ~/ws/winter/src/SemOpenVoc-Nav/docker/.env << 'EOF'
LOCAL_IP=192.168.123.100
SAM3_URL=http://YOUR_GPU_IP:8000
LOCALIZATION=true
SEMANTIC=true
SEMANTIC_MAP=/root/.ros/semantic_map.json
USE_LOCALIZATION=False
EOF
```

### 6.2 Launch full stack
```bash
docker compose --profile full up
```

This starts: `robot` → `bridge` → `perception` (localization mode) → `nav` (semantic) → `audio`.

### 6.3 Integration test sequence

**Test 1 — Single object navigation:**
```bash
# Trigger voice recording
docker run --rm -it --network host \
  -e RMW_IMPLEMENTATION=rmw_cyclonedds_cpp -e ROS_DOMAIN_ID=0 \
  g1_auto_nav_base:latest bash -c \
  "source /opt/ros/kilted/setup.bash && \
   ros2 service call /voice_query std_srvs/srv/Trigger"
```
Say: *"go to the red chair"*

Expected: Robot says *"Walking to red chair"* and navigates to ≈1m in front of it.

---

**Test 2 — Chained waypoints:**

Say: *"go to the red chair and then the whiteboard"*

Expected: Robot says *"Following route: red chair → whiteboard"*, navigates to chair, then whiteboard, then says *"Route complete"*.

---

**Test 3 — Rejection below threshold:**

Say: *"hello"* or any phrase unrelated to your objects.

Expected: Robot says *"[phrase] not found"* and does not move.

---

**Test 4 — Text injection (no voice needed):**
```bash
docker run --rm -it --network host \
  -e RMW_IMPLEMENTATION=rmw_fastrtps_cpp -e ROS_DOMAIN_ID=1 \
  g1_auto_nav_base:latest bash -c \
  "source /opt/ros/kilted/setup.bash && \
   ros2 topic pub /semantic_nav/query std_msgs/String \
     \"data: 'go to the whiteboard'\" --once"
```
Expected: Same behaviour as voice trigger, no audio required.

---

## Reference: Compose Profiles

| Profile | Services Started | Use Case |
|---------|-----------------|----------|
| `robot` | robot | TF check only |
| `mapping` | robot, perception, bridge | SLAM mapping session |
| `nav` | robot, perception, nav, bridge | Nav2 testing (no voice) |
| `semantic` | semantic_pipeline, sam3 | Offline object extraction |
| `full` | robot, perception, nav, bridge, audio | Complete runtime system |

**Usage:**
```bash
docker compose --profile mapping up         # mapping session
docker compose --profile full up            # full runtime
docker compose --profile full up --detach   # run in background
docker compose --profile full down          # stop all
docker compose --profile full logs -f nav   # stream logs from nav container
```

---

## Reference: Environment Variables

| Variable | Default | Description |
|----------|---------|-------------|
| `LOCAL_IP` | `192.168.123.100` | Your machine's IP on the G1 subnet — **must be set** |
| `SAM3_URL` | `http://127.0.0.1:8000` | SAM3 server endpoint |
| `LOCALIZATION` | `false` | `true` to run RTABMap in localization mode |
| `SEMANTIC` | `false` | `true` to launch semantic nav nodes with Nav2 |
| `SEMANTIC_MAP` | `/root/.ros/semantic_map.json` | Path inside container to semantic map |
| `USE_LOCALIZATION` | `False` | Nav2 internal SLAM flag (keep `False` when RTABMap provides localization) |
| `DISPLAY` | inherited from host | X11 display for RViz |

---

## Troubleshooting

### ROS 2 nodes can't discover each other
```
Symptom: ros2 topic list on Domain 1 shows nothing.
Fix:
  1. Confirm all containers use --network host (check docker compose ps)
  2. Check firewall: sudo ufw allow 7400:7500/udp
  3. Confirm ROS_DOMAIN_ID values: 0 for robot/audio/bridge, 1 for perception/nav
```

### Mic packets not arriving in Docker
```
Symptom: voice_query prints "Recording for 8s (250 packets)..." but nothing transcribes.
Fix:
  1. Confirm LOCAL_IP matches your actual 192.168.123.x IP exactly
  2. Test packet check script from host directly (Phase 1.7) — if host fails, it's a network issue
  3. Ensure voice mode was activated: publish api_id=1008, mode=1 on Domain 0
  4. Check container is on --network host (not bridge)
```

### RTABMap not receiving camera data
```
Symptom: /rtabmap/cloud_map is empty; SLAM never initializes.
Fix:
  1. Check rgbd_sync receives all three topics:
     ros2 topic hz /rgbd_image  (Domain 1, inside perception container)
  2. Verify camera topics remap correctly in g1_slam_icp.launch.xml
  3. Check frame_id of camera_info matches the TF frame in URDF
```

### URDF fails with "no such child link"
```
Symptom: robot_state_publisher crashes on startup.
Fix:
  1. Run check_urdf inside container (Phase 2.3 verify step)
  2. Ensure all 3 waist joints still have matching parent/child links — only type= was changed
  3. Confirm Dex3 URDF links exist if you replaced hand definitions
```

### Nav2 goal immediately cancelled / robot doesn't move
```
Symptom: Nav2 accepts goal then immediately reports FAILED.
Fix:
  1. Check costmap is not entirely lethal — look in RViz (/local_costmap/costmap)
  2. If floor-level obstacles from camera scan fill the costmap: increase range_min
  3. Confirm cmd_vel is bridged to Domain 0: ros2 topic hz /cmd_vel on Domain 0
  4. Confirm robot is localized: TF map->odom->base_link must be active
```

### CLIP always rejects queries (even obvious matches)
```
Symptom: Every query returns score < 0.70, robot says "[query] not found".
Fix:
  1. Run test_clip_matching.py with your actual object names and test queries
  2. Temporarily lower clip_threshold in params.yaml to 0.50 for testing
  3. Ensure object names in semantic_map.json are descriptive (e.g. "red chair" not "chair1")
  4. Rephrase queries to more closely match object label language
```

### RViz crashes / no display
```
Symptom: rviz2 exits with "cannot connect to X server".
Fix:
  1. Run on host: xhost +local:docker
  2. Confirm DISPLAY is set: echo $DISPLAY (should be :0 or :1)
  3. Confirm X11 socket is mounted: -v /tmp/.X11-unix:/tmp/.X11-unix
```

### SAM3 server OOM / CUDA out of memory
```
Symptom: sam3 container crashes with CUDA OOM during semantic_pipeline.
Fix:
  1. Reduce batch by processing fewer frames: modify rtabmapExtract to subsample
     frames every 5th instead of every frame
  2. Use a smaller GPU or reduce image resolution in camera launch file
  3. Set PYTORCH_CUDA_ALLOC_CONF=max_split_size_mb:512 in Dockerfile.sam3
```
