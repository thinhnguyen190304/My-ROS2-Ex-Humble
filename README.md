# My ROS 2 Robot — Mobile Manipulator (ROS 2 Jazzy + Gazebo Harmonic + MoveIt 2)

> **Nhánh `ros2-jazzy`:** bản port từ ROS 2 Humble + Gazebo Classic sang **ROS 2 Jazzy + Gazebo Harmonic**, MoveIt 2 (Jazzy) và `gz_ros2_control`.
>
> ⚠️ **Trạng thái kiểm thử:** các thay đổi đã được kiểm tra **tĩnh** (XML/xacro/SDF/world parse, Python compile, YAML parse, `bash -n`) nhưng **chưa chạy runtime** trong môi trường tạo commit (không có WSL/ROS 2 Jazzy). Hãy chạy checklist ở cuối README trên Ubuntu 24.04 + Jazzy trước khi demo. Bản **Humble + Gazebo Classic đã chạy** nằm ở nhánh [`main`](../../tree/main).

Robot di động dẫn động vi sai (2 bánh chủ động + cầu bi đỡ) gắn **cánh tay 2 bậc tự do + bàn gắp song song**, có camera và LiDAR, mô phỏng trong căn nhà 3D trên Gazebo Harmonic, điều khiển/lập kế hoạch bằng MoveIt 2.

## Thay đổi khi port sang Jazzy + Harmonic

| Thành phần | Humble + Gazebo Classic (nhánh `main`) | Jazzy + Gazebo Harmonic (nhánh này) |
|---|---|---|
| Simulator | `gazebo_ros` (`gazebo.launch.py`, `spawn_entity.py`) | `ros_gz_sim` (`gz_sim.launch.py`, `ros_gz_sim create`) |
| Cầu nối ROS ↔ Gazebo | Plugin `libgazebo_ros_*` | `ros_gz_bridge parameter_bridge` + `ros_gz_image image_bridge` |
| Bánh xe vi sai | `libgazebo_ros_diff_drive.so` | `gz-sim-diff-drive-system` (`gz::sim::systems::DiffDrive`) |
| Joint states | `joint_state_broadcaster` (chỉ tay + bàn gắp) | `gz-sim-joint-state-publisher-system` (toàn bộ khớp) + bridge `gz.msgs.Model` → `sensor_msgs/JointState` |
| Điều khiển tay + bàn gắp | `gazebo_ros2_control/GazeboSystem`, `libgazebo_ros2_control.so` | `gz_ros2_control/GazeboSimSystem`, plugin `gz_ros2_control-system` (`gz_ros2_control::GazeboSimROS2ControlPlugin`) |
| Camera | `libgazebo_ros_camera.so` | sensor `type="camera"` + `<topic>/camera/image_raw</topic>`, `<camera_info_topic>/camera/camera_info</camera_info_topic>`, `<gz_frame_id>camera_link</gz_frame_id>`, `gz-sim-sensors-system` (ogre2) |
| LiDAR | `ray` + `libgazebo_ros_ray_sensor.so` | `gpu_lidar` + `<lidar>` + `<topic>/scan</topic>` + `<gz_frame_id>lidar_link</gz_frame_id>` |
| World SDF | SDF 1.7, `<state>`, script vật liệu Gazebo Classic, mesh `model://bowl` | SDF 1.9; bake pose từ `<state>` vào `<pose>` model; thay vật liệu script bằng `ambient/diffuse/specular`; thay mesh bowl bằng hình trụ cùng kích thước; thêm plugin `Physics`, `UserCommands`, `SceneBroadcaster`, `Sensors` |
| `ros2_control` config | Có `joint_state_broadcaster`, `state_publish_rate` | Bỏ `joint_state_broadcaster` (bridge đã phát `/joint_states`), bỏ `state_publish_rate`, giữ `arm_controller` + `gripper_controller` |
| SRDF MoveIt | Link `left_finger`/`right_finger` (không tồn tại) | Sửa đúng `f1`/`f2`; `disable_collisions` dùng đúng tên link thật (`link1`, `link2`, …) |
| TF cho MoveIt | Static `world -> base_footprint` | Static `world -> odom`; `odom -> base_footprint` do DiffDrive phát qua `/tf` |
| Practice box | `spawn_box` được khai báo nhưng không đưa vào `LaunchDescription` | Spawn `practice_box` sau khi robot spawn xong (dùng `OnProcessExit`) |
| WSL/Batch | Mặc định `Ubuntu-22.04`, ROS `humble` | Mặc định `Ubuntu-24.04`, ROS `jazzy` (đổi bằng `ROS_WSL_DISTRO` / `ROS_DISTRO`) |
| Teleop | `arm_teleop.py` không giới hạn khớp | Kẹp giá trị khớp trong `[-1.57, 1.57]` và bàn gắp trong `[0, 0.25]` |

Các phần giữ nguyên: cấu trúc package, tên link/joint, thông số hình học, `simple_control.py`, `grasp_logic.py` (attach/detach vật ảo trong MoveIt planning scene), `control_arm_easy.launch.py`, bố cục world (vị trí tủ, kệ, bàn, tường).

## Cấu trúc repo

```text
.
├── bt6/                          # Khu vực làm việc chính của đồ án (bản cuối)
│   ├── ros2_ws/src/
│   │   ├── my_robot_description/     # xacro/URDF, launch display, RViz config
│   │   ├── my_robot_bringup/         # launch Gazebo Harmonic, worlds, controller config, script teleop
│   │   └── my_robot_moveit_config/   # SRDF, kinematics, OMPL, launch MoveIt, RViz
│   ├── install_ros2.sh / install_moveit.sh   # cài ROS 2 Jazzy + MoveIt 2 (Ubuntu 24.04)
│   ├── run_ros.sh                     # helper chạy trong WSL/Linux (build/simulate/teleop/...)
│   ├── ros_wsl.bat                    # wrapper WSL dùng chung cho các file .bat
│   ├── run_simulation.bat             # khởi động Gazebo + robot
│   ├── control_robot.bat              # lái xe bằng bàn phím
│   ├── control_arm_keyboard.bat       # điều khiển tay + gắp/nhả
│   ├── control_arm.bat                # điều khiển tay bằng MoveIt (RViz)
│   ├── control_arm_easy.bat           # rqt_joint_trajectory_controller
│   ├── grasp_object.bat               # menu attach/detach nhanh
│   ├── view_camera.bat / debug_cmd_vel.bat / test_force_move.bat
│   ├── HUONG_DAN_SU_DUNG.md           # hướng dẫn demo từng bước (tiếng Việt)
│   ├── HUONG_DAN_CAI_CHO_MAY_KHAC.md  # cài đặt trên máy Windows mới
│   └── *.pptx, *.webm                 # slide và video minh họa quá trình làm
├── final project/project_step1/  # snapshot bước 1 của đồ án (tham khảo, vẫn là bản Humble)
├── ros2_ws/                      # bài tập trên lớp (bt3 + _disabled/bt4–bt6, bản Humble)
├── ros2_ws_bt4/ ros2_ws_bt5/ ros2_ws_bt6/  # snapshot từng buổi học (tham khảo, bản Humble)
└── README.md
```

Mã nguồn đang chạy của đồ án nằm trong **`bt6/ros2_ws/src/`**. Các thư mục bài tập/snapshot được giữ nguyên làm tư liệu học tập.

## Yêu cầu

- Windows 11 + WSL2 với **Ubuntu 24.04** (hoặc Ubuntu 24.04 native/VM có GPU/software rendering).
- **ROS 2 Jazzy** Desktop + `ros-jazzy-ros-gz` (Gazebo Harmonic), `ros-jazzy-ros2-control`, `ros-jazzy-ros2-controllers`, `ros-jazzy-gz-ros2-control`, `ros-jazzy-xacro`, `ros-jazzy-robot-state-publisher`, `ros-jazzy-joint-state-publisher-gui`, `ros-jazzy-rqt-joint-trajectory-controller`, `ros-jazzy-rqt-image-view`.
- MoveIt 2 cho Jazzy (`ros-jazzy-moveit`) nếu dùng `control_arm.bat` / `grasp_logic.py`.

## Cài đặt nhanh

1. Cài WSL2 + Ubuntu 24.04 (nếu chưa có):

   ```powershell
   wsl --install -d Ubuntu-24.04
   ```

2. Cài ROS 2 Jazzy + MoveIt 2 bên trong Ubuntu (copy các script từ repo sang WSL rồi chạy):

   ```bash
   chmod +x install_ros2.sh install_moveit.sh
   ./install_ros2.sh
   ./install_moveit.sh
   source ~/.bashrc
   ```

3. Build workspace lần đầu (cũng được tự động gọi khi bấm `run_simulation.bat`):

   ```bash
   cd bt6
   ./run_ros.sh build
   ```

## Chạy demo

### Cách 1 — Windows (nhấp đúp file `.bat` trong `bt6/`)

1. `run_simulation.bat` — build workspace và mở Gazebo Harmonic với căn nhà 3D + robot + practice box (đợi 10–30 giây; lần đầu Gazebo có thể lâu hơn do khởi tạo render).
2. `control_robot.bat` — lái xe: `i` tiến, `,` lùi, `j`/`l` xoay trái/phải, `u`/`o` cua, `1`/`2`/`3` chọn tốc độ, `k` dừng.
3. `control_arm_keyboard.bat` — điều khiển tay: `w`/`s` vai lên/xuống, `a`/`d` khuỷu co/duỗi, `o`/`c` mở/đóng bàn gắp, `g`/`h` gắp/nhả (attach/detach trong MoveIt).
4. (Tùy chọn) `control_arm.bat` — lập kế hoạch tay bằng MoveIt trong RViz; `control_arm_easy.bat` — kéo thanh trượt khớp bằng RQT.
5. (Tùy chọn) `view_camera.bat` — xem camera (`/camera/image_raw`).

> Nếu tên bản WSL khác `Ubuntu-24.04`, đặt biến môi trường trước khi chạy:
> `set ROS_WSL_DISTRO=Ten-Distro-Cua-Ban` (hoặc `$env:ROS_WSL_DISTRO="..."` trong PowerShell).

### Cách 2 — Trực tiếp trong WSL/Linux

```bash
cd bt6
chmod +x run_ros.sh
./run_ros.sh simulate     # build + Gazebo Harmonic
./run_ros.sh robot        # cửa sổ khác: lái xe
./run_ros.sh arm          # cửa sổ khác: điều khiển tay + gắp
./run_ros.sh arm-moveit   # tùy chọn: MoveIt + RViz
./run_ros.sh grasp attach # hoặc detach
./run_ros.sh camera
```

Chi tiết kịch bản demo từng bước: [`bt6/HUONG_DAN_SU_DUNG.md`](bt6/HUONG_DAN_SU_DUNG.md). Hướng dẫn cài trên máy mới: [`bt6/HUONG_DAN_CAI_CHO_MAY_KHAC.md`](bt6/HUONG_DAN_CAI_CHO_MAY_KHAC.md).

## Thông số robot

| Thành phần | Thông số |
|---|---|
| Thân xe | hộp 0.6 × 0.4 × 0.2 m, khối lượng 30 kg, `base_footprint` → `base_link` cao 0.15 m |
| Bánh chủ động | 2 bánh bán kính 0.10 m, khoảng cách 2 bánh 0.50 m, trục quay `y` |
| Cầu trước | cầu bi bán kính 0.10 m, ma sát thấp |
| Tay | `shoulder_joint`, `elbow_joint` (revolute, ±1.57 rad, trục `y`), `arm_base` → `gripper_base` |
| Bàn gắp | `left_finger_joint`, `right_finger_joint` (prismatic 0–0.25 m) |
| Camera | 640×480, 10 Hz gắn trên `camera_link` (x=0.25, z=0.21) |
| LiDAR | 360 tia, tầm 0.12–12 m, 10 Hz gắn trên `lidar_link` |

## Kiến trúc điều khiển (Jazzy)

```text
Bàn phím (simple_control.py) ──/cmd_vel (Twist)──► ros_gz_bridge ──► gz-sim DiffDrive ──► bánh xe
Bàn phím (arm_teleop.py) ──/arm_controller/joint_trajectory──► joint_trajectory_controller ──► gz_ros2_control ──► Gazebo
                         └─/gripper_controller/joint_trajectory─► joint_trajectory_controller ──► gz_ros2_control ──► Gazebo
grasp_logic.py ──/apply_planning_scene (MoveIt)──► gắn/nhả vật ảo "grasped_object" vào gripper_base
MoveIt (move_group + RViz) ──FollowJointTrajectory action──► arm_controller / gripper_controller
Gazebo sensors ──► /scan, /camera/image_raw, /camera/camera_info ──► ros_gz_bridge / ros_gz_image
Gazebo DiffDrive / JointStatePublisher ──► /tf, /odom, /joint_states ──► ros_gz_bridge
```

- Cấu hình controller: `bt6/ros2_ws/src/my_robot_bringup/config/arm_controllers.yaml`.
- Launch mô phỏng: `bt6/ros2_ws/src/my_robot_bringup/launch/my_robot_gazebo.launch.py` (bản XML tương đương: `my_robot_gazebo.launch.xml`).
- Lưu ý: `grasp_logic.py` chỉ gắn vật **trong planning scene của MoveIt** (phục vụ minh họa/lập kế hoạch), không tạo lực gắp vật lý trong Gazebo.

## Checklist kiểm thử trên Ubuntu 24.04 + Jazzy

Chạy lần lượt và ghi lại kết quả trước khi demo:

```bash
source /opt/ros/jazzy/setup.bash
cd bt6
./run_ros.sh build                                  # 1. colcon build không lỗi
source ros2_ws/install/setup.bash

# 2. Kiểm tra mô tả robot và world
xacro ros2_ws/src/my_robot_description/urdf/my_robot.urdf.xacro > /tmp/my_robot.urdf
gz sdf -k ros2_ws/src/my_robot_bringup/worlds/final_project.world

# 3. Chạy mô phỏng (cửa sổ 1)
./run_ros.sh simulate
```

```bash
# Cửa sổ 2 — kiểm tra topic, controller, TF
ros2 topic list | grep -E '^/(clock|cmd_vel|odom|tf|joint_states|scan|camera/image_raw|camera/camera_info)$'
ros2 control list_controllers          # kỳ vọng arm_controller + gripper_controller: active
ros2 run tf2_tools view_frames         # kỳ vọng world -> odom -> base_footprint -> base_link -> ...
./run_ros.sh robot                     # thử lái xe
./run_ros.sh arm                       # thử tay + bàn gắp
./run_ros.sh grasp attach              # cần move_group đang chạy (arm-moveit)
./run_ros.sh arm-moveit                # RViz + Motion Planning
```

Các điểm cần kiểm tra kỹ khi chạy thật (vì chưa test runtime):

- `gz_ros2_control` có load đúng `arm_controllers.yaml` qua `$(find my_robot_bringup)` và controller spawner chuyển `active` không.
- Bridge `/joint_states` (gz `Model` → ROS `JointState`) có đủ tên khớp và robot_state_publisher dựng đúng TF bánh + tay không.
- DiffDrive có nhận `/cmd_vel` sau bridge và phát `/odom`, `/tf` (`odom -> base_footprint`) không.
- Camera/LiDAR có topic dữ liệu (nếu WSL/VM không có GPU: thử `export LIBGL_ALWAYS_SOFTWARE=1` trước khi chạy `simulate`).
- `practice_box.sdf` spawn đúng vị trí và không bị rơi xuyên sàn.
- `move_group` khởi động với SRDF đã sửa và static TF `world -> odom` không xung đột TF.

## Xử lý sự cố nhanh

| Lỗi | Cách xử lý |
|---|---|
| `run_simulation.bat` báo không tìm thấy WSL / ROS | Kiểm tra `wsl -l -v`; cài ROS 2 Jazzy; đặt `ROS_WSL_DISTRO` đúng tên distro (mặc định `Ubuntu-24.04`) |
| `bash\r: No such file or directory` | Đã xử lý bằng `.gitattributes` (`*.sh text eol=lf`); nếu file cũ còn CRLF, chạy `git add --renormalize .` |
| `colcon build` lỗi package | Chạy `./run_ros.sh build` xem log; xoá `bt6/ros2_ws/{build,install,log}` rồi build lại |
| Không thấy plugin `gz-sim-*` / `gz_ros2_control-system` | Cài đủ gói bằng `bt6/install_ros2.sh` (đặc biệt `ros-jazzy-ros-gz`, `ros-jazzy-gz-ros2-control`) |
| Gazebo không mở / lỗi OpenGL trên WSL | Cập nhật driver GPU Windows; thử `export LIBGL_ALWAYS_SOFTWARE=1`; kiểm tra WSLg (`wsl --update`) |
| Không mở được camera | Chạy `cai_dat_camera_tool.bat` hoặc `./run_ros.sh install-camera` (`ros-jazzy-rqt-image-view`) |
| MoveIt không có `move_group` | Cài MoveIt bằng `bt6/install_moveit.sh` |
| Robot không nhận phím | Click chuột vào cửa sổ terminal điều khiển trước khi bấm phím |

## Ghi chú

- Repo còn chứa slide/video minh họa (`.pptx`, `.webm`) và các workspace bài tập cũ; nếu chỉ cần code đồ án, tải thư mục `bt6/ros2_ws/src` là đủ.
- Một số package được khởi tạo từ template khóa học ROS 2 của Edouard Renard (giữ nguyên thông tin maintainer gốc trong `package.xml`).
