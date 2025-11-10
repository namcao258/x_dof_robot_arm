# Motor Placement và Torque Calculation - Giải Thích Chi Tiết

## Vấn Đề User Phát Hiện

User nhận xét:
> "Tôi thấy vị trí đặt các động cơ đang sai khác với các joint.
> Cụ thể động cơ 1 được đặt ở đế, động cơ 2 lại được đặt ở J1.
> Cho nên nếu tôi quay J2 thì thực ra là đang quay động cơ 3 mất."

**User HOÀN TOÀN ĐÚNG!** Đây là một điểm QUAN TRỌNG cần làm rõ.

---

## Physical Motor Placement (Robot Thực Tế)

### Quy Tắc Đặt Motor

Trong robot serial manipulator thực tế:

```
Motor i:
  - LOCATION: Đặt tại Joint (i-1) [hoặc link i-1]
  - CONTROLS: Joint i rotation
  - BEARS LOAD: Từ Joint i đến end-effector
```

### Ví Dụ UR5 (6-DOF):

```
┌────────────────────────────────────────────────────┐
│                                                    │
│  Base (Ground)                                     │
│    ↓                                               │
│  Motor 1 @ Base → controls J1 (base rotation)     │
│    ↓                                               │
│  J1 (Joint 1 frame)                                │
│    ↓                                               │
│  Motor 2 @ J1 → controls J2 (shoulder)            │
│    ↓                                               │
│  J2 (Joint 2 frame)                                │
│    ↓                                               │
│  Motor 3 @ J2 → controls J3 (elbow)               │
│    ↓                                               │
│  J3 (Joint 3 frame)                                │
│    ↓                                               │
│  Motor 4 @ J3 → controls J4 (wrist 1)             │
│    ↓                                               │
│  J4 (Joint 4 frame)                                │
│    ↓                                               │
│  Motor 5 @ J4 → controls J5 (wrist 2)             │
│    ↓                                               │
│  J5 (Joint 5 frame)                                │
│    ↓                                               │
│  Motor 6 @ J5 → controls J6 (wrist 3)             │
│    ↓                                               │
│  J6 → End-Effector (TCP)                          │
│                                                    │
└────────────────────────────────────────────────────┘
```

### Mapping Rõ Ràng:

| Motor Index | Physical Location | Controls Joint | Bears Load From |
|-------------|-------------------|----------------|-----------------|
| Motor 1     | @ Base            | J1             | J1 → EE         |
| Motor 2     | @ J1              | J2             | J2 → EE         |
| Motor 3     | @ J2              | J3             | J3 → EE         |
| Motor 4     | @ J3              | J4             | J4 → EE         |
| Motor 5     | @ J4              | J5             | J5 → EE         |
| Motor 6     | @ J5              | J6             | J6 → EE         |

---

## Torque Calculation Logic

### Code Hiện Tại (motor_selection_gui_advanced.py:899)

```python
# Calculate for each joint
for joint_idx in range(self.robot.dof):
    # ... code ...

    # Sum all links AFTER this joint
    for i in range(joint_idx, self.robot.dof):
        link_mass = self.link_masses[i].get()
        link_length = self.robot.dh_params[i].a
        # ... calculate cumulative mass & CoG ...
```

### Logic Giải Thích:

Khi tính torque cho **joint_idx**:
- Motor điều khiển joint này chịu tải của: `Joint[joint_idx]` đến `End-Effector`
- Vòng lặp `for i in range(joint_idx, self.robot.dof)` tính tổng khối lượng và CoG của tất cả links từ joint_idx trở đi
- Đây là **ĐÚNG** theo physical motor placement!

### Ví Dụ Cụ Thể:

**Tính torque cho Joint 2 (joint_idx = 1):**

```python
for i in range(1, 6):  # i = 1, 2, 3, 4, 5
    # Tính mass và CoG của:
    # - Link 2 (J2 → J3)
    # - Link 3 (J3 → J4)
    # - Link 4 (J4 → J5)
    # - Link 5 (J5 → J6)
    # - Link 6 (J6 → EE)
```

**Motor 2 location**: @ J1 (physically)
**Motor 2 controls**: J2 rotation
**Motor 2 bears**: Load từ J2 đến EE

→ **ĐÚNG!** Motor 2 phải chịu tải từ link 2, 3, 4, 5, 6 + payload.

---

## DH Frames vs Motor Locations

### DH Frame System:

```
Frame 0 (Base) → Frame 1 @ J1 → Frame 2 @ J2 → ... → Frame N @ JN
```

**DH frames** định nghĩa coordinate systems để tính FK/IK.

### Motor Locations (Physical):

```
Motor 1 @ Base → Motor 2 @ J1 → Motor 3 @ J2 → ... → Motor N @ J(N-1)
```

**Motor locations** là nơi động cơ được gắn vật lý lên robot.

### Quan Hệ:

```
Motor i:
  - Location: link_positions[i-1]  (DH frame i-1)
  - Controls: Joint i
  - Load calculation: sum(masses[i:N])
```

---

## Kết Luận

1. **Code hiện tại là ĐÚNG** về logic torque calculation
2. **Motor placement** vật lý: Motor i @ Joint (i-1)
3. **Load calculation**: Motor i chịu tải từ Joint i → EE
4. **User quan sát đúng**: Motor 1 @ Base, Motor 2 @ J1, Motor 3 @ J2...

### Điều Cần Làm Rõ:

Trong documentation và visualization, cần **làm rõ**:
- Motor index vs Joint index
- Motor physical location
- Torque calculation logic

### Không Cần Fix Code:

Torque calculation **ĐÚNG RỒI**! Chỉ cần:
- Document rõ ràng hơn
- Có thể thêm visualization hiển thị motor placement
- Giải thích trong GUI/README

---

## Recommendation

### Option 1: Thêm Documentation

Thêm tooltip/help text trong GUI giải thích:
```
"Motor i is mounted at Joint (i-1) location but controls Joint i rotation.
Torque calculation includes load from Joint i to end-effector."
```

### Option 2: Visualization Enhancement

Trong visualization, hiển thị:
- Joint frames (J1, J2, J3...)
- Motor locations (M1 @ Base, M2 @ J1, M3 @ J2...)
- Load distribution arrows

### Option 3: Clear Labeling

Trong results table:
```
| Motor Index | Location | Controls | Required Torque |
|-------------|----------|----------|-----------------|
| Motor 1     | Base     | J1       | XX.XX Nm       |
| Motor 2     | J1       | J2       | XX.XX Nm       |
| Motor 3     | J2       | J3       | XX.XX Nm       |
```

---

**Status**: Code logic is CORRECT. Documentation and visualization need enhancement.
