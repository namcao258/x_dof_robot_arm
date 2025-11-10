# xDOF Robot Arm - Kinematics Toolkit

Một thư viện Python chuyên nghiệp để tính toán động học thuận (Forward Kinematics) và động học ngược (Inverse Kinematics) cho robot tay máy nhiều bậc tự do (DOF).

## Tính năng chính

### 🎯 Động học
- **Forward Kinematics (FK)**: Tính toán vị trí và hướng của end-effector từ góc khớp
- **Inverse Kinematics (IK)**: Tính toán góc khớp từ vị trí mong muốn
  - Phương pháp số (Numerical): Jacobian-based, damped least squares
  - Phương pháp giải tích (Analytical): Closed-form solutions cho robot cụ thể
  - Tối ưu hóa (Optimization): Scipy-based optimization
  - Tìm tất cả nghiệm và chọn nghiệm tốt nhất

### 📐 Tham số DH (Denavit-Hartenberg)
- Hỗ trợ cả hai quy ước: Standard (Craig) và Modified (Khalil-Kleinfinger)
- Quản lý bảng DH với giao diện hướng đối tượng
- Lưu/đọc cấu hình từ file JSON
- Robot có sẵn: 2-DOF, 3-DOF Planar, PUMA 560, SCARA, Stanford Arm

### 🛡️ Kiểm tra và Xác thực
- Kiểm tra giới hạn khớp (Joint limits)
- Phát hiện singularity (manipulability index)
- Xác thực workspace
- Kiểm tra vận tốc và gia tốc
- Báo cáo chi tiết về vi phạm và cảnh báo

### 🛤️ Lập quỹ đạo (Trajectory Planning)
- Nội suy tuyến tính (Linear interpolation)
- Đa thức bậc 3 (Cubic polynomial)
- Đa thức bậc 5 (Quintic polynomial)
- Trapezoidal velocity profile
- Quỹ đạo trong không gian Cartesian
- Đảm bảo tính liên tục của vận tốc và gia tốc

### 🎨 Trực quan hóa
- Plot 3D robot configuration
- Animation chuyển động
- Hiển thị workspace (2D/3D)
- So sánh nhiều cấu hình
- Hiển thị coordinate frames
- Vẽ quỹ đạo end-effector
- **✨ NEW: Fixed workspace** - Không gian 3D cố định, không zoom khi robot di chuyển
- Ground plane và base coordinate frame tại origin

### 🔧 Tiện ích
- Chuyển đổi góc (degrees/radians)
- Ma trận biến đổi (transformation matrices)
- Rotation matrices (Euler angles, quaternions, RPY)
- Jacobian matrix
- Pseudo-inverse với damping

### 🔌 Motor Selection (NEW!)
- Tính toán moment và công suất yêu cầu
- Lựa chọn động cơ tự động dựa trên tải trọng
- Database động cơ servo, stepper, BLDC
- Tính toán gear ratio phù hợp
- GUI trực quan cho việc chọn động cơ

## Cài đặt

### 🎁 Option 1: Standalone Application (Không cần Python!)

**Khuyên dùng cho người dùng cuối không biết lập trình**

1. Download file `xDOF_Robotics_Toolkit.exe` từ [Releases](#)
2. Double-click để chạy - không cần cài đặt gì cả!
3. GUI sẽ khởi động tự động

**Build từ source:**
```bash
# Cài PyInstaller
pip install pyinstaller

# Build application
build.bat

# File .exe sẽ nằm trong dist/
```

Xem chi tiết trong [BUILD_INSTRUCTIONS.md](BUILD_INSTRUCTIONS.md)

### 🐍 Option 2: Python Library (Cho developers)

#### Yêu cầu
- Python 3.7+
- NumPy
- Matplotlib
- SciPy (optional, cho optimization và spline)
- Pillow (cho DH from Image tool)

#### Cài đặt các thư viện

```bash
pip install numpy matplotlib scipy pillow
```

hoặc dùng requirements.txt:

```bash
pip install -r requirements.txt
```

## Cấu trúc dự án

```
xdof_robotarm/
├── Core Modules
│   ├── config.py                       # Cấu hình toàn cục
│   ├── d_h_table.py                   # Quản lý bảng DH parameters
│   ├── utils.py                        # Hàm tiện ích (transformations, rotations)
│   ├── fk.py                          # Forward Kinematics solver
│   ├── invk.py                        # Inverse Kinematics solver
│   ├── validation.py                   # Kiểm tra và xác thực
│   ├── trajectory_planning.py          # Lập quỹ đạo
│   ├── visualization.py                # Trực quan hóa 3D
│   └── motor_selection.py              # Tính toán và lựa chọn động cơ
│
├── Unified Library (NEW!)
│   └── robotics_toolkit.py             # ⭐ Thư viện tích hợp tất cả chức năng
│
├── GUI Applications
│   ├── motor_selection_gui_advanced.py # GUI tích hợp hoàn chỉnh (FK, IK, Motor)
│   ├── dh_from_image.py               # Tool trích xuất DH từ hình ảnh
│   ├── launcher.py                     # Menu launcher
│   └── robotics_app.py                 # 🎁 Entry point cho standalone app
│
├── Build System (NEW!) 🎁
│   ├── robotics_app.spec               # PyInstaller spec file
│   ├── build.bat                       # Build script cho Windows
│   └── BUILD_INSTRUCTIONS.md           # Hướng dẫn build chi tiết
│
└── Documentation
    ├── README.md                       # Tài liệu này
    ├── MOTOR_PLACEMENT_EXPLANATION.md  # Giải thích motor placement
    ├── FINAL_SUMMARY.md                # Tóm tắt project
    └── requirements.txt                # Danh sách thư viện cần thiết
```

## Sử dụng nhanh

### 1. Chạy GUI Advanced (Khuyên dùng!)

```bash
python launcher.py
# Chọn option 9: Motor Selection GUI (Advanced - with DH)
```

Hoặc trực tiếp:
```bash
python motor_selection_gui_advanced.py
```

### 2. Tool trích xuất DH từ hình ảnh

```bash
python launcher.py
# Chọn option 10: DH from Image Tool
```

### 3. Sử dụng Thư viện Robotics Toolkit (NEW!)

**Cách 1: Sử dụng robot có sẵn**

```python
from robotics_toolkit import RoboticsToolkit
import numpy as np

# Tạo robot từ preset
robot = RoboticsToolkit.from_preset('ur5')

# Forward Kinematics
joints = np.deg2rad([0, -90, 90, 0, 90, 0])
position = robot.fk(joints)
print(f"End-effector position: {position}")

# Inverse Kinematics
target_pos = [0.5, 0.3, 0.2]
solutions = robot.ik(target_pos, num_attempts=10)
if solutions:
    print(f"Found {len(solutions)} solutions")
    print(f"Best solution: {np.rad2deg(solutions[0].joint_values)}")

# Motor torque calculation
link_masses = [3.7, 8.4, 2.3, 1.2, 1.2, 0.25]  # kg
result = robot.calculate_motor_torques(
    link_masses=link_masses,
    payload_mass=2.0,
    safety_factor=1.5
)
print(f"Required motor torques: {result['motor_torques']}")

# Visualization
robot.plot(joints, show_frames=True)
```

**Cách 2: Tạo robot custom từ DH parameters**

```python
from robotics_toolkit import RoboticsToolkit, create_robot

# Tạo robot 2-DOF
dh_params = [
    {'theta': 0, 'd': 0, 'a': 1.0, 'alpha': 0, 'joint_type': 'revolute'},
    {'theta': 0, 'd': 0, 'a': 1.0, 'alpha': 0, 'joint_type': 'revolute'}
]

robot = create_robot(dh_params, convention='modified', name='My2DOF')

# Sử dụng như bình thường
position = robot.fk([45, 30])
print(f"Position: {position}")
```

**Cách 3: Hàm tiện ích nhanh**

```python
from robotics_toolkit import quick_fk, quick_ik

# Forward Kinematics nhanh
pos = quick_fk('2dof', [45, 30])
print(f"Position: {pos}")

# Inverse Kinematics nhanh
solutions = quick_ik('2dof', [1.2, 0.8, 0])
if solutions:
    print(f"Joint angles: {solutions[0].joint_values}")
```

### 4. Sử dụng trực tiếp core modules (Cách cũ)

```python
from d_h_table import create_2dof_planar
from fk import ForwardKinematics
from invk import InverseKinematics
import numpy as np

# Tạo robot 2-DOF
robot = create_2dof_planar()

# Forward Kinematics
fk = ForwardKinematics(robot)
joints = np.array([45, 30])  # degrees
position = fk.get_position(joints)
print(f"End-effector position: {position}")

# Inverse Kinematics
ik = InverseKinematics(robot, fk)
target = np.array([1.2, 0.8, 0])
solution = ik.solve(target)
print(f"Joint solution: {solution.joint_values}")
```

## Ví dụ chi tiết với Robotics Toolkit

### Ví dụ 1: Forward Kinematics đầy đủ (với pose)

```python
from robotics_toolkit import RoboticsToolkit
import numpy as np

# Tạo robot UR5
robot = RoboticsToolkit.from_preset('ur5')

# Tính FK - chỉ vị trí
joints = np.deg2rad([0, -90, 90, 0, 90, 0])
position = robot.fk(joints)
print(f"Position: {position}")

# Tính FK - đầy đủ pose (vị trí + orientation)
pose = robot.fk(joints, return_pose=True)
print(f"Position: {pose['position']}")
print(f"Orientation (RPY): {np.rad2deg(pose['orientation'])}")

# Lấy Jacobian matrix
J = robot.get_jacobian(joints)
print(f"Jacobian shape: {J.shape}")

# Trực quan hóa
robot.plot(joints, show_frames=True)
```

### Ví dụ 2: Inverse Kinematics với orientation

```python
from robotics_toolkit import RoboticsToolkit
import numpy as np

robot = RoboticsToolkit.from_preset('ur5')

# IK chỉ vị trí
target_pos = [0.4, 0.2, 0.3]
solutions = robot.ik(target_pos, num_attempts=10)

if solutions:
    print(f"Tìm được {len(solutions)} nghiệm")
    best = solutions[0]
    print(f"Best solution: {np.rad2deg(best.joint_values)}")
    print(f"Error: {best.error:.6f}")

# IK với cả orientation (RPY in radians)
target_orient = np.deg2rad([0, 90, 0])  # Roll, Pitch, Yaw
solutions = robot.ik(target_pos, target_orientation=target_orient, num_attempts=5)

if solutions:
    print(f"Found solution with orientation constraint")
    print(f"Joints: {np.rad2deg(solutions[0].joint_values)}")
```

### Ví dụ 3: Tính toán Motor Torque

```python
from robotics_toolkit import RoboticsToolkit

robot = RoboticsToolkit.from_preset('ur5')

# Thông số robot UR5 (kg)
link_masses = [3.7, 8.4, 2.3, 1.2, 1.2, 0.25]
payload_mass = 5.0  # 5 kg payload

# Tính motor torque
result = robot.calculate_motor_torques(
    link_masses=link_masses,
    payload_mass=payload_mass,
    safety_factor=1.5
)

print("\n=== MOTOR TORQUE RESULTS ===")
for i, torque in enumerate(result['motor_torques']):
    print(f"Motor {i+1}: {torque:.2f} Nm")
    print(f"  Location: {result['motor_locations'][i]}")
    print(f"  Peak: {result['peak_torques'][i]:.2f} Nm")

print(f"\nTotal robot mass: {result['total_mass']:.2f} kg")
```

### Ví dụ 4: Lập quỹ đạo (Trajectory Planning)

```python
from robotics_toolkit import RoboticsToolkit
import numpy as np

robot = RoboticsToolkit.from_preset('2dof')

# Định nghĩa waypoints (trong joint space)
waypoints = [
    np.deg2rad([0, 0]),
    np.deg2rad([45, 30]),
    np.deg2rad([90, 60]),
    np.deg2rad([45, 90])
]

# Lập quỹ đạo
trajectory = robot.plan_trajectory(
    waypoints=waypoints,
    method='cubic',
    duration=4.0
)

print(f"Trajectory points: {len(trajectory['positions'])}")
print(f"Duration: {trajectory['time_stamps'][-1]:.2f}s")

# Animate trajectory
robot.animate_trajectory(trajectory)
```

### Ví dụ 5: Tạo robot custom và lưu vào JSON

```python
from robotics_toolkit import RoboticsToolkit, create_robot

# Tạo robot custom 3-DOF
dh_params = [
    {'theta': 0, 'd': 0.5, 'a': 0, 'alpha': 90, 'joint_type': 'revolute'},
    {'theta': 0, 'd': 0, 'a': 1.0, 'alpha': 0, 'joint_type': 'revolute'},
    {'theta': 0, 'd': 0, 'a': 0.8, 'alpha': 0, 'joint_type': 'revolute'}
]

robot = create_robot(dh_params, convention='modified', name='Custom3DOF')

# Lưu vào JSON
robot.dh_table.save_to_json('my_custom_robot.json')

# Đọc lại từ JSON
robot2 = RoboticsToolkit.from_json('my_custom_robot.json')

# Test FK
pos = robot2.fk([45, 30, -20])
print(f"End-effector position: {pos}")
```

### Ví dụ 6: Tìm tất cả nghiệm IK và chọn tốt nhất

```python
from robotics_toolkit import RoboticsToolkit
import numpy as np

robot = RoboticsToolkit.from_preset('2dof')

target = [1.0, 1.0, 0]

# Tìm nhiều nghiệm
solutions = robot.ik(target, num_attempts=20)

print(f"\nTìm được {len(solutions)} nghiệm:")
for i, sol in enumerate(solutions):
    joints_deg = np.rad2deg(sol.joint_values)
    print(f"  Nghiệm {i+1}: [{joints_deg[0]:.1f}°, {joints_deg[1]:.1f}°], error={sol.error:.6f}")

# Chọn nghiệm gần với cấu hình hiện tại nhất
current_joints = np.deg2rad([30, 30])
best_idx = np.argmin([np.linalg.norm(sol.joint_values - current_joints) for sol in solutions])
print(f"\nNghiệm tốt nhất (gần current nhất): Nghiệm {best_idx + 1}")
```

## Robot có sẵn

### Educational Robots

#### 2-DOF Planar Robot
```python
robot = RoboticsToolkit.from_preset('2dof')
# hoặc: robot = get_robot('2dof')
```
- 2 khớp quay (revolute)
- Chiều dài link: [1.0, 1.0] m
- Phù hợp cho học tập và demo
- Dễ dàng visualization và debugging

#### 3-DOF Planar Robot
```python
robot = RoboticsToolkit.from_preset('3dof')
```
- 3 khớp quay
- Chiều dài link: [1.0, 0.8, 0.6] m
- Điều khiển được cả orientation
- Tốt cho trajectory planning demo

### Industrial Robots

#### Universal Robots UR3
```python
robot = RoboticsToolkit.from_preset('ur3')
```
- 6-DOF collaborative robot
- Payload: 3 kg
- Reach: 500 mm
- Modified DH convention
- Nhỏ gọn, phù hợp cho desktop applications

#### Universal Robots UR5 ⭐
```python
robot = RoboticsToolkit.from_preset('ur5')
```
- 6-DOF collaborative robot
- Payload: 5 kg
- Reach: 850 mm
- Modified DH convention
- Robot công nghiệp phổ biến nhất

#### Universal Robots UR10
```python
robot = RoboticsToolkit.from_preset('ur10')
```
- 6-DOF collaborative robot
- Payload: 10 kg
- Reach: 1300 mm
- Modified DH convention
- Tải trọng lớn, phạm vi rộng

### Classic Research Robots

#### PUMA 560
```python
robot = RoboticsToolkit.from_preset('puma560')
```
- Robot công nghiệp 6-DOF cổ điển
- Có spherical wrist
- Standard DH convention
- Reference robot trong nghiên cứu

#### SCARA Robot
```python
robot = RoboticsToolkit.from_preset('scara')
```
- 4-DOF (RRRP)
- 1 khớp prismatic (Z-axis)
- Phù hợp cho assembly và pick-and-place
- Nhanh và chính xác trong mặt phẳng

#### Stanford Arm
```python
robot = RoboticsToolkit.from_preset('stanford')
```
- 6-DOF với 1 prismatic joint
- Robot nghiên cứu cổ điển
- Standard DH convention

## Tạo Robot tùy chỉnh

```python
from d_h_table import create_custom_robot

# Tạo robot 4-DOF custom
robot = create_custom_robot(
    link_lengths=[1.0, 0.8, 0.6, 0.4],
    link_twists=[0, 0, 0, 90],
    link_offsets=[0, 0, 0, 0],
    joint_types=['revolute', 'revolute', 'revolute', 'revolute'],
    name="My Custom Robot"
)
```

## Cấu hình

Chỉnh sửa file `config.py` để thay đổi:

- Đơn vị góc (degrees/radians)
- Tham số IK (phương pháp, tolerance, iterations)
- Giới hạn vận tốc/gia tốc
- Cài đặt visualization
- Cài đặt validation

Ví dụ:
```python
# config.py
USE_DEGREES = True
IK_METHOD = "numerical"
IK_MAX_ITERATIONS = 100
IK_TOLERANCE = 1e-4
```

## API Reference

### RoboticsToolkit (Unified Library) ⭐ NEW!

#### Factory Methods
- `RoboticsToolkit.from_preset(robot_name)` - Tạo robot từ preset ('2dof', '3dof', 'puma560', 'ur5', 'ur3', 'ur10', 'scara', 'stanford')
- `RoboticsToolkit.from_dh_params(dh_params, convention, name)` - Tạo robot từ DH parameters
- `RoboticsToolkit.from_json(filepath)` - Đọc robot từ file JSON

#### Forward Kinematics
- `fk(joint_values, return_pose=False)` - Tính FK, trả về position hoặc full pose
- `fk_transform(joint_values)` - Trả về ma trận biến đổi 4x4
- `get_link_positions(joint_values)` - Lấy vị trí tất cả các link
- `get_jacobian(joint_values)` - Tính Jacobian matrix

#### Inverse Kinematics
- `ik(target_position, target_orientation=None, method='numerical', num_attempts=5)` - Giải IK với nhiều nghiệm
- `ik_single(target_position, target_orientation=None, method='numerical')` - Giải IK với một lần thử

#### Motor Selection & Torque
- `calculate_motor_torques(link_masses, payload_mass=0, joint_config=None, safety_factor=1.5)` - Tính moment động cơ cần thiết

#### Trajectory Planning
- `plan_trajectory(waypoints, method='cubic', duration=None)` - Lập quỹ đạo trong joint space
- `plan_cartesian_trajectory(target_positions, duration=None)` - Lập quỹ đạo trong Cartesian space

#### Visualization
- `plot(joint_values, show_frames=False)` - Vẽ robot configuration
- `animate_trajectory(trajectory, interval=50)` - Animate trajectory

#### Configuration Info
- `dof` - Số bậc tự do
- `convention` - Quy ước DH ('standard' hoặc 'modified')
- `dh_table` - Bảng DH parameters

#### Convenience Functions
- `create_robot(dh_params, convention, name)` - Tạo RoboticsToolkit nhanh
- `quick_fk(robot_name, joint_values)` - FK nhanh cho preset robot
- `quick_ik(robot_name, target_position, num_attempts)` - IK nhanh cho preset robot

---

### Core Modules (Low-level API)

#### ForwardKinematics
- `compute(joint_values)` - Tính FK
- `get_position(joint_values)` - Lấy vị trí EE
- `get_orientation(joint_values)` - Lấy orientation EE
- `get_jacobian(joint_values)` - Tính Jacobian
- `compute_manipulability(joint_values)` - Tính manipulability index

#### InverseKinematics
- `solve(target_position, target_orientation, method)` - Giải IK
- `solve_multiple(target_position, num_attempts)` - Tìm nhiều nghiệm
- `find_best_solution(...)` - Tìm nghiệm tốt nhất
- `solve_for_trajectory(waypoints)` - Giải IK cho quỹ đạo

#### TrajectoryPlanner
- `plan_joint_trajectory(waypoints, method)` - Lập quỹ đạo trong joint space
- `plan_cartesian_trajectory(start, waypoints)` - Lập quỹ đạo trong Cartesian space
- `plan_point_to_point(start, goal)` - Chuyển động điểm-điểm

#### RobotValidator
- `validate(joint_values)` - Kiểm tra cấu hình
- `validate_trajectory(trajectory)` - Kiểm tra quỹ đạo
- `is_configuration_valid(joint_values)` - Kiểm tra nhanh
- `clip_to_limits(joint_values)` - Cắt về giới hạn

#### RobotVisualizer
- `plot_robot(joint_values)` - Vẽ robot
- `plot_trajectory(trajectory)` - Vẽ quỹ đạo
- `animate_trajectory(trajectory)` - Tạo animation
- `plot_workspace(num_samples)` - Vẽ workspace

#### MotorSelector
- `calculate_required_torque_simple(...)` - Tính torque đơn giản
- `select_motor(required_torque, motor_database)` - Chọn động cơ từ database

## Mở rộng

### Thêm robot mới

Tạo hàm trong `d_h_table.py`:

```python
def create_my_robot() -> DHTable:
    dh_params = [
        DHParameter(theta=0, d=..., a=..., alpha=..., joint_type='revolute'),
        # ... thêm các khớp khác
    ]
    return DHTable(dh_params, convention='standard', name='My Robot')
```

### Thêm phương pháp IK giải tích

Tạo class trong `invk.py`:

```python
class IK_MyRobot:
    @staticmethod
    def solve(target_position, robot_params):
        # Giải pháp closed-form
        # ...
        return solutions
```

## Troubleshooting

### IK không hội tụ
- Tăng `IK_MAX_ITERATIONS` trong config
- Thử phương pháp khác: 'optimization'
- Điều chỉnh `IK_DAMPING_FACTOR`
- Kiểm tra target có nằm trong workspace không

### Visualization không hiển thị
- Đảm bảo matplotlib đã cài đúng
- Thử backend khác: `plt.switch_backend('TkAgg')`
- Kiểm tra biến môi trường DISPLAY (Linux)

### Lỗi import
- Chạy từ thư mục gốc của project
- Kiểm tra Python path: `export PYTHONPATH="${PYTHONPATH}:$(pwd)"`

## Đóng góp

Mọi đóng góp đều được hoan nghênh! Vui lòng:
1. Fork repository
2. Tạo branch mới
3. Commit changes
4. Push và tạo Pull Request

## License

MIT License - Xem file LICENSE để biết thêm chi tiết

## Tác giả

xDOF Robotics Team

## Tài liệu tham khảo

1. Craig, J. J. (2005). Introduction to Robotics: Mechanics and Control
2. Siciliano, B., et al. (2009). Robotics: Modelling, Planning and Control
3. Spong, M. W., et al. (2006). Robot Modeling and Control
4. Lynch, K. M., & Park, F. C. (2017). Modern Robotics

## Changelog

### Version 2.0.0 (2025) - Major Refactor ⭐

**Unified Library**
- ✨ Tạo `robotics_toolkit.py` - Thư viện tích hợp tất cả chức năng
- ✨ API đơn giản, dễ sử dụng với factory methods
- ✨ Convenience functions: `quick_fk`, `quick_ik`, `create_robot`

**GUI Enhancements**
- ✨ `motor_selection_gui_advanced.py` - GUI tích hợp hoàn chỉnh
  - Tab Forward Kinematics với 3D visualization
  - Tab Inverse Kinematics với target orientation (RPY)
  - Tab Motor Selection với torque calculation
  - Motor angle sliders (M1-M6) điều khiển Joint angles
  - DH Convention selector (Standard/Modified)
  - Manual DH input với validation
- ✨ `dh_from_image.py` - Tool trích xuất DH từ hình ảnh robot
  - Đánh dấu joints và axes trên hình ảnh
  - Tự động tính toán DH parameters
  - Export ra JSON

**Motor Placement Understanding**
- 📚 Làm rõ motor placement: Motor i @ Joint (i-1) controls Joint i
- 📚 Documentation chi tiết trong `MOTOR_PLACEMENT_EXPLANATION.md`
- 📚 Info button trong GUI giải thích motor placement logic
- ✅ Verified torque calculation là chính xác

**DH Frames**
- ✅ Revert base transformation - sử dụng pure DH frames
- ✅ J1 xoay quanh Y-axis là đúng cho Modified DH với alpha=90°
- ✅ Hỗ trợ UR3, UR5, UR10 với DH parameters chuẩn

**Project Cleanup**
- 🧹 Xóa 13+ file test/demo không cần thiết
- 🧹 Consolidate code vào unified library
- 🧹 Giữ lại `motor_selection_gui_advanced.py` và `launcher.py`
- 📚 Cập nhật documentation toàn diện

### Version 1.0.0 (2024)
- Phát hành lần đầu
- Forward/Inverse Kinematics
- Trajectory planning
- Visualization
- Validation
- Multiple robot presets (2DOF, 3DOF, PUMA560, SCARA, Stanford)
