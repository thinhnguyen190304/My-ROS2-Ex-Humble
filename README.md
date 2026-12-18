# My ROS 2 Robot — Mobile Manipulator (ROS 2 Humble + Gazebo Classic + MoveIt 2)

Robot di động dẫn động vi sai (2 bánh chủ động + cầu bi đỡ) gắn **cánh tay 2 bậc tự do + bàn gắp song song**, có camera và LiDAR, được mô phỏng trong một căn nhà 3D trên Gazebo và điều khiển/lập kế hoạch bằng MoveIt 2.

> **Trạng thái:** nhánh `main` là bản **ROS 2 Humble + Gazebo Classic** đã chạy và được dùng để demo đồ án.
> Bản port sang **ROS 2 Jazzy + Gazebo Harmonic** nằm ở nhánh [`ros2-jazzy`](../../tree/ros2-jazzy) (xem ghi chú kiểm thử trong README của nhánh đó).

## Tính năng

- **Mô hình robot dạng module xacro**: `my_robot_description` (thân, bánh xe, tay 2 khớp, bàn gắp, camera, LiDAR).
- **Mô phỏng Gazebo Classic**: sân nhà 3D (`final_project.world`) có bàn ghế, tủ, tường; điều khiển bánh vi sai qua plugin `libgazebo_ros_diff_drive.so`; khớp tay + bàn gắp qua `gazebo_ros2_control` (`joint_trajectory_controller`).
- **MoveIt 2**: cấu hình SRDF, kinematics KDL, OMPL, Pilz Cartesian limits, controller manager cho tay và bàn gắp.
- **Điều khiển bằng bàn phím**:
  - `simple_control.py` — lái xe (publish `geometry_msgs/Twist` lên `/cmd_vel`).
  - `arm_teleop.py` — điều khiển tay + bàn gắp (publish `JointTrajectory`) và gắp/nhả logic qua MoveIt.
  - `grasp_logic.py` — attach/detach vật ảo `grasped_object` vào `gripper_base` trong MoveIt planning scene (`/apply_planning_scene`).
- **Cảm biến**: camera RGB (`camera` sensor) và LiDAR 360 tia (`ray` sensor), xem bằng `rqt_image_view` / RViz.
- **Script Windows tiện dụng**: các file `.bat` trong `bt6/` tự động gọi WSL, **không còn đường dẫn cứng** `/mnt/d/Documents/...`; có thể đổi bản WSL bằng biến môi trường `ROS_WSL_DISTRO` (mặc định `Ubuntu-22.04`).

## Cấu trúc repo

```text
.
├── bt6/                          # Khu vực làm việc chính của đồ án (bản cuối)
│   ├── ros2_ws/src/
│   │   ├── my_robot_description/     # xacro/URDF, launch display, RViz config
│   │   ├── my_robot_bringup/         # launch Gazebo, worlds, controller config, script teleop
│   │   └── my_robot_moveit_config/   # SRDF, kinematics, OMPL, launch MoveIt, RViz
│   ├── install_ros2.sh / install_moveit.sh   # cài ROS 2 Humble + MoveIt 2 (Ubuntu 22.04)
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
├── final project/project_step1/  # snapshot bước 1 của đồ án (tham khảo)
├── ros2_ws/                      # bài tập trên lớp (bt3 + _disabled/bt4–bt6)
├── ros2_ws_bt4/ ros2_ws_bt5/ ros2_ws_bt6/  # snapshot từng buổi học (tham khảo)
└── README.md
```

Các thư mục `final project/`, `ros2_ws/`, `ros2_ws_bt4..6/`, `bt6/sample code/` là **bản lưu quá trình học**; mã nguồn đang chạy của đồ án nằm trong **`bt6/ros2_ws/src/`**.

## Yêu cầu

- Windows 11 + WSL2 với Ubuntu 22.04 (hoặc Ubuntu 22.04 native).
- ROS 2 **Humble** (Desktop) + Gazebo Classic + `gazebo_ros_pkgs` + `xacro`, `robot_state_publisher`, `joint_state_publisher_gui`, `rqt_image_view`, `rqt_joint_trajectory_controller`.
- MoveIt 2 (`ros-humble-moveit`) nếu dùng `control_arm.bat` / `grasp_logic.py`.

## Cài đặt nhanh

1. Cài WSL2 + Ubuntu 22.04 (nếu chưa có):

   ```powershell
   wsl --install -d Ubuntu-22.04
   ```

2. Cài ROS 2 Humble + MoveIt 2 bên trong Ubuntu (copy các script từ repo sang WSL rồi chạy):

   ```bash
   chmod +x install_ros2.sh install_moveit.sh
   ./install_ros2.sh
   ./install_moveit.sh
   ```

3. Build workspace lần đầu (cũng được tự động gọi khi bấm `run_simulation.bat`):

   ```bash
   cd bt6
   ./run_ros.sh build
   ```

## Chạy demo

### Cách 1 — Windows (nhấp đúp file `.bat` trong `bt6/`)

1. `run_simulation.bat` — build workspace và mở Gazebo với căn nhà 3D + robot (đợi 10–30 giây).
2. `control_robot.bat` — lái xe: `i` tiến, `,` lùi, `j`/`l` xoay trái/phải, `u`/`o` cua, `1`/`2`/`3` chọn tốc độ, `k` dừng.
3. `control_arm_keyboard.bat` — điều khiển tay: `w`/`s` vai lên/xuống, `a`/`d` khuỷu co/duỗi, `o`/`c` mở/đóng bàn gắp, `g`/`h` gắp/nhả (attach/detach trong MoveIt).
4. (Tùy chọn) `control_arm.bat` — lập kế hoạch tay bằng MoveIt trong RViz; `control_arm_easy.bat` — kéo thanh trượt khớp bằng RQT.
5. (Tùy chọn) `view_camera.bat` — xem camera (chọn topic ảnh, thường là `/camera/image_raw`).

> Nếu đổi tên bản WSL khác `Ubuntu-22.04`, đặt biến môi trường trước khi chạy:
> `set ROS_WSL_DISTRO=Ten-Distro-Cua-Ban` (hoặc `$env:ROS_WSL_DISTRO="..."` trong PowerShell).

### Cách 2 — Trực tiếp trong WSL/Linux

```bash
cd bt6
chmod +x run_ros.sh
./run_ros.sh simulate     # build + Gazebo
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

## Kiến trúc điều khiển

```text
Bàn phím (simple_control.py) ──/cmd_vel (Twist)──► gazebo_ros_diff_drive ──► bánh xe
Bàn phím (arm_teleop.py) ──/arm_controller/joint_trajectory──► joint_trajectory_controller ──► ros2_control ──► Gazebo
                         └─/gripper_controller/joint_trajectory─► joint_trajectory_controller ──► ros2_control ──► Gazebo
grasp_logic.py ──/apply_planning_scene (MoveIt)──► gắn/nhả vật ảo "grasped_object" vào gripper_base
MoveIt (move_group + RViz) ──FollowJointTrajectory action──► arm_controller / gripper_controller
```

- Cấu hình controller: `bt6/ros2_ws/src/my_robot_bringup/config/arm_controllers.yaml` (update rate 50 Hz; `joint_state_broadcaster`, `arm_controller`, `gripper_controller`).
- Launch mô phỏng: `bt6/ros2_ws/src/my_robot_bringup/launch/my_robot_gazebo.launch.py` (robot_state_publisher → Gazebo → spawn robot → spawner các controller).
- Lưu ý: `grasp_logic.py` chỉ gắn vật **trong planning scene của MoveIt** (phục vụ minh họa/lập kế hoạch), không tạo lực gắp vật lý trong Gazebo.

## Xử lý sự cố nhanh

| Lỗi | Cách xử lý |
|---|---|
| `run_simulation.bat` báo không tìm thấy WSL / ROS | Kiểm tra `wsl -l -v`; cài ROS 2 Humble; đặt `ROS_WSL_DISTRO` đúng tên distro |
| `bash\r: No such file or directory` | Đã xử lý bằng `.gitattributes` (`*.sh text eol=lf`); nếu file cũ còn CRLF, chạy `git add --renormalize .` hoặc `sed -i 's/\r$//' bt6/run_ros.sh` |
| `colcon build` lỗi package | Chạy `./run_ros.sh build` để xem log; xoá `bt6/ros2_ws/{build,install,log}` rồi build lại |
| Không mở được camera | Chạy `cai_dat_camera_tool.bat` (cài `ros-humble-rqt-image-view`) rồi chọn topic ảnh |
| MoveIt không có `move_group` | Cài MoveIt bằng `bt6/install_moveit.sh` |
| Robot không nhận phím | Click chuột vào cửa sổ terminal điều khiển trước khi bấm phím |

## Ghi chú

- Repo còn chứa slide/video minh họa (`.pptx`, `.webm`) và các workspace bài tập cũ; nếu chỉ cần code đồ án, tải thư mục `bt6/ros2_ws/src` là đủ.
- `bt6/LUU_Y.txt` là ghi chú nhỏ đi kèm bộ điều khiển (đã sửa tên file lỗi mã hoá từ bản gốc).
- Một số package được khởi tạo từ template khóa học ROS 2 của Edouard Renard (giữ nguyên thông tin maintainer gốc trong `package.xml`).
