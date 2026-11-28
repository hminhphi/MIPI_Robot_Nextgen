# Kế hoạch huấn luyện RL cho MIPI (Isaac Sim 6.2 / Isaac Lab 3.0)

Tài liệu này là kế hoạch huấn luyện, không phải code hoàn chỉnh. Mọi con số đều gắn nhãn nguồn:

| Nhãn | Nghĩa |
|---|---|
| `[T]` | Copy từ DDT_Lab – Tita (wheel-legged biped, Isaac Lab) |
| `[F]` | Copy từ Flamingo (Isaac-RL-Two-wheel-Legged-Bot) |
| `[A]` | Copy từ Isaac Lab 3.0 – task `velocity` / ANYmal-D |
| `[P]` | Giá trị khởi tạo riêng của dự án, **phải tune**, không phải số từ paper |
| `[?]` | Chưa có dữ liệu, chờ thông số servo / đo trên robot thật |

Quy ước đơn vị: SI. Góc: rad. Trục `base_link`: **Z-up, X-forward, Y-left**, đã kiểm tra bằng FK + render (xem §3).

---

## 1. Yêu cầu → ánh xạ vào MDP

| Yêu cầu | Cơ chế trong MDP | Giai đoạn | Tiêu chí đánh giá |
|---|---|---|---|
| Cân bằng | `track_lin_vel_xy_exp` với command = 0, `flat_orientation_l2` | S1 | Không ngã 60 s, RMS pitch < 2° |
| Tải 0–2 kg trong thân | `randomize_rigid_body_mass` + `randomize_rigid_body_com` trên `base_link` | S3 | Tỉ lệ ngã < 2% ở 0/1/2 kg |
| Nhiều tốc độ | `UniformVelocityCommandCfg` liên tục khi train, lưới rời rạc khi eval | S2 | RMSE tracking < 0.15 m/s |
| Bị đẩy vẫn giữ vị trí | `push_by_setting_velocity` + `rel_standing_envs` + reward `hold_position_xy_l2` | S4 | Trở về trong 0.05 m sau < 2 s |
| Đứng yên trên dốc | Terrain dốc cố định + command = 0 + `bad_orientation` | S5 | Trôi < 0.15 m trong 60 s ở 5/10/15° |
| Đi lên dốc | Terrain dốc + command `vx > 0` hướng lên | S5 | Đi 5 m ở 10° không ngã |

Ba yêu cầu cuối **không** dùng chung một scene: S3 (tải) và S4 (push) chạy trên mặt phẳng, S5 chạy trên terrain dốc. Lý do: terrain dốc làm nhiễu tín hiệu học cân bằng ở giai đoạn đầu.

---

## 2. Cơ sở tham chiếu — lấy gì, bỏ gì

| Nguồn | Robot | Lấy | Không lấy |
|---|---|---|---|
| [DDT_Lab – Tita](https://github.com/DDTRobot/DDT_Lab) | wheel-legged biped, 4 actuator | Bộ reward, dải domain randomization, `dt=0.005 / decimation=4` | Thuật toán NP3O; `feet_air_time`; `base_height=0.3` |
| [Flamingo](https://github.com/jaykorea/Isaac-RL-Two-wheel-Legged-Bot) | 2-wheel legged | Tách action hip-position + wheel-velocity, `termination_penalty`, `joint_pos_limits` | `scale=1.25` cho hip (robot ta chỉ có 0.35 rad) |
| [Upkie / ppo_balancer](https://codeberg.org/upkie/ppo_balancer) | wheeled biped | Triết lý: cân bằng bằng bánh, hip chỉ phụ; PD balancer làm baseline an toàn | Chỉ chạy wheel-only, không có tải |
| [Wheel-Legged-Gym](https://github.com/clearlab-sustech/Wheel-Legged-Gym) | closed-chain wheel-legged | Cách xử lý cơ cấu kín (rút gọn về khớp chủ) | VMC/không dùng Isaac |
| [LocoWheeledLegged](https://github.com/zhaozijie2022/LocoWheeledLegged) | Go2W | Low-pass filter action, regularization posture, mẹo ổn định training | Kích thước/tỉ lệ robot |
| [LimX TRON1](https://github.com/limxdynamics/tron1-rl-deploy-python) | wheel-foot biped | 50 Hz policy / 500 Hz low-level, history encoder, export ONNX | Số khớp, reward đặc thù của họ |
| [Ascento (arXiv 2005.11435)](https://arxiv.org/abs/2005.11435) | 2-wheel jumping biped | Mô hình LQR làm baseline/đối chứng, hiểu giới hạn hip | Cơ cấu nhảy |
| [Sim-to-real dưới tải động (arXiv 2204.04340)](https://arxiv.org/pdf/2204.04340) | biped mang tải | Curriculum tăng tải dần, DR khối lượng/CoM | Tải 5 kg gắn ngoài |
| [Push recovery curriculum (C69)](https://www.fabioruggiero.name/web/files/Papers/C69.pdf) | biped | Tăng dần biên độ đẩy theo hiệu suất | — |
| [Fall recovery wheeled biped (arXiv 2606.14270)](https://arxiv.org/pdf/2606.14270v1) | armless wheeled biped | Teacher-student, terrain dốc, ngã rồi tự đứng | Phần tự đứng dậy (ngoài scope) |

Điểm chung của các project trên: **action hybrid** (khớp chân = position, bánh = velocity), **reward tracking vận tốc dạng exp**, **DR khối lượng + CoM + friction + push**.

---

## 3. Trạng thái asset hiện tại (đo từ `mipi_robot.urdf`)

Đo bằng FK (`yourdfpy`) ở `q = 0`:

| Đại lượng | Giá trị |
|---|---|
| Link / joint | 10 / 9, **4 khớp chủ động** |
| Khớp chủ động | `hip_lower_L/R` (revolute), `wheel_L/R_joint` (continuous) |
| Khớp mimic | `inner_L/R` = `±2.5655·q_hip`, `pin_L/R` = `∓0.7284·q_hip` |
| Tổng khối lượng (không tải) | **0.610 kg** (thân 0.35; mỗi bên: leg 0.039 + bánh 0.09) |
| CoM trong `base_link` | **(0.0069, −0.0005, −0.0194)** m |
| CoM cách mặt đất | **0.070 m** |
| Bán kính bánh | 0.0325 m |
| Khoảng cách 2 bánh | 0.1385 m (tâm trục lệch −1.75 mm — chấp nhận được) |
| Chiều cao `base_link` khi đứng | **0.0899 m** |
| Tầm khớp hip | L `[−0.24, +0.11]`, R `[−0.11, +0.24]` → **0.35 rad ≈ 20°** |
| Giới hạn bánh (placeholder) | 2 N·m, 50 rad/s → **1.63 m/s** |

### 3.1 Ba lỗi phải sửa trước khi train

1. **`pin_R` limit `[−0.1, +0.1]` quá chặt.** `pin_R = 0.7284·q_hip_R`, nên khi `q_hip_R > 0.137` thì `pin_R > 0.1` → khớp bị chặn, cơ cấu 4-bar kẹt. `pin_L` cùng công thức đạt tới 0.175. Sửa `pin_R` thành `[−0.20, +0.20]` (hoặc đối xứng với `pin_L`).
2. **`inner_*` limit `±0.60` hơi hẹp.** `inner = 2.5655·q_hip` đạt ±0.616 ở biên hip. Nới thành `±0.70`.
3. **`pin_L` vs `pin_R` bất đối xứng** (`[−1,1]` vs `[−0.1,0.1]`) → nếu để nguyên, policy sẽ học lệch trái/phải và symmetry augmentation ở §9 bị sai.

Đây là lỗi hình học, không phải lỗi train. Nếu không sửa, PhysX/Newton sẽ giải bài toán constraint khác với mô hình bạn thiết kế.

### 3.2 Những điểm đã kiểm tra và đúng

- `base_link` là **Z-up**; bánh nằm dưới (`z = −0.0574`), trục quay bánh = `+Y`, trục hip = `+Y`. Render 2 góc nhìn ở `q=0` cho thấy robot đứng thẳng, chân và bánh khớp nhau.
- Visual thân có `rpy = (π/2, 0, π)` là **đúng**: phép quay này đưa trục "up" của mesh lên `+Z` của `base_link` (đã render xác nhận ở `q=0`). Đừng "sửa" tiếp.
- Inertia dương toàn bộ, mesh tồn tại, không có link treo.

### 3.3 Kiểm tra khả thi tải 2 kg (quan trọng nhất)

Tải 2 kg = **3.3× khối lượng robot**. Mô-men tĩnh cần để giữ CoM lệch `d` khỏi điểm tiếp xúc:

`τ = M·g·d`, với `M = 2.61 kg` (robot + tải).

| Lệch CoM `d` | Mô-men tĩnh cần | % ngân sách 2 N·m |
|---|---|---|
| 0.01 m | 0.256 N·m | 13% |
| 0.02 m | 0.512 N·m | 26% |
| 0.03 m | 0.768 N·m | 38% |
| 0.05 m | 1.28 N·m | 64% |
| 0.08 m | 2.05 N·m | **102% — không đứng được** |

Hệ quả thiết kế: **CoM của tải phải nằm trong ±0.04 m quanh trục bánh**. Với tải 2 kg đặt lệch `x` so với trục bánh, CoM tổng lệch `= 2.0·x/2.61 = 0.77x`. Vậy `x = ±0.04 m` → CoM lệch 0.031 m → 0.79 N·m (40% ngân sách); `x = ±0.05 m` → 0.98 N·m (49%). Ghi thành yêu cầu cơ khí, không phải giả định.

Kiểm tra thêm: thể tích trong thân ~0.9 L ⇒ 2 kg cần mật độ ~2200 kg/m³ (khối kim loại). Nếu "vật nặng" là pin/foam mật độ thấp thì **không lọt vào thân** — cần xác nhận lại vật liệu tải.

---

## 4. Thông số cơ cấu chấp hành — bảng cần bạn điền

Chưa có datasheet servo, nên mọi thứ dưới đây là `[?]`. Các giá trị quyết định chất lượng sim-to-real:

| Tham số | Hip servo | Wheel BLDC | Đo/ lấy từ đâu |
|---|---|---|---|
| `τ_max` (N·m) | 2.0 (từ URDF, placeholder) | 2.0 (placeholder) | datasheet / đo dòng stall |
| `ω_max` (rad/s) | 4 (placeholder) | 50 (placeholder) | datasheet không tải |
| Tỉ số truyền | ? | ? | tháo hộp số đếm răng |
| Quán tính rotor | ? | ? | datasheet, hoặc `armature = J_rotor·N²` |
| Điện trở / back-EMF | ? | ? | để dùng `DCMotorCfg` |
| Độ phân giải encoder | ? | ? | số xung/vòng |
| Trễ truyền (ms) | ? | ? | đo trên MCU thật |
| Backlash (rad) | ? | ? | đo bằng tay |

Bộ điều khiển mặc định (suy ra từ URDF, **không phải** từ datasheet):

| Khớp | Kiểu | `stiffness` | `damping` | Cơ sở |
|---|---|---|---|---|
| `hip_lower_*` | position (`ImplicitActuator` hoặc `DelayedPDActuator`) | 15 N·m/rad | 0.5 N·m·s/rad | Ở biên action 0.1 rad → 1.5 N·m = 75% `τ_max`; `d ≈ 2√(k·I_leg)` |
| `wheel_*` | velocity (`DCMotorCfg`) | — | 0.04 N·m·s/rad | `τ_max/ω_max = 2/50` |

Khi có datasheet, cập nhật bảng trên rồi chạy lại S0 + S1 (≈ 30 phút) trước khi tin bất kỳ kết quả nào.

---

## 5. Thiết lập mô phỏng

### 5.1 Tần số — khác các project tham chiếu, có lý do

Chu kỳ bất ổn định của con lắc ngược: `ω_n = √(g/h)`.

| Trường hợp | `h` | `ω_n` | Hằng số thời gian |
|---|---|---|---|
| Không tải | 0.070 m | 11.8 rad/s | 85 ms |
| Tải 2 kg, giữa thân | ~0.085 m | 10.7 rad/s | 93 ms |
| Tải 2 kg, đỉnh thân | ~0.124 m | 8.9 rad/s | 112 ms |

So sánh: Tita/Flamingo cao ~0.5–1 m nên `ω_n ≈ 3–4 rad/s`, chạy 50 Hz là đủ. Với MIPI, 50 Hz (20 ms) chỉ còn ~4 bước quyết định trong một hằng số thời gian → quá chậm.

| Tham số | Giá trị | Nguồn |
|---|---|---|
| `sim.dt` | **0.0025 s** (400 Hz) | `[P]` — nhỏ hơn `[T]` 0.005 vì `ω_n` của MIPI lớn gấp ~3× |
| `decimation` | **4** → policy 100 Hz | `[P]`, khớp trực tiếp với tần số deploy |
| `episode_length_s` | 20 | `[T]`, `[F]` |
| Khi deploy | 100–200 Hz policy, 500 Hz–1 kHz low-level | `[TRON1]` cho tầng thấp |

Nếu FPS là vấn đề, thử `dt=0.005 / decimation=2` (100 Hz policy) — nhưng **không** dùng 50 Hz cho giai đoạn S1.

### 5.2 Contact offset — bẫy của robot tí hon

PhysX mặc định `contactOffset ≈ 0.02 m`, bằng **62% bán kính bánh** (0.0325 m). Để nguyên thì bánh sẽ "lơ lửng"/xuyên mặt đất và policy học sai chiều cao.

Đặt lại trên collider: `contact_offset = 0.002 m`, `rest_offset = 0.0 m`. Trong Isaac Lab 3.0 đây là thuộc tính schema của collider (`collision_props=` lúc spawn), **không** phải tham số global. Với PhysX dùng `PhysxCollisionCfg(contact_offset=..., rest_offset=...)`; với Newton dùng `NewtonShapeCfg`. Phải set lại sau mỗi lần convert URDF→USD.

### 5.3 Chuyển URDF → USD

```python
UrdfConverterCfg(
    asset_path=".../mipi_robot.urdf",
    usd_dir=".../usd/mipi",
    fix_base=False,
    merge_fixed_joints=True,
    convert_mimic_joints_to_normal_joints=False,   # giữ mimic thật
    joint_drive=UrdfConverterCfg.JointDriveCfg(
        target_type={"wheel_.*": "velocity", ".*": "position"},
    ),
)
```

Lưu ý: `merge_fixed_joints=True` sẽ gộp `imu_link` vào `base_link` — chấp nhận được (không có sensor gắn trên `imu_link` trong sim).

### 5.4 Mimic — rủi ro số 1 của asset này

Importer 6.2 ghi mimic vào schema **`NewtonMimicAPI`** (`newton:mimicEnabled`, `newton:mimicCoef0/1`, `newton:mimicJoint`), không phải constraint của PhysX. Nghĩa là:

- **Newton backend**: mimic được giải như constraint thật. Đây là đường chính.
- **PhysX / OVPhysX**: các thuộc tính `newton:*` bị bỏ qua → `inner_*`/`pin_*` **không bị ràng buộc**, cơ cấu 4-bar sập. Đừng giả định PhysX chạy được mimic chỉ vì import không báo lỗi.

Kế hoạch:

1. **Chính**: Newton backend + mimic thật, kiểm tra ở S0 test 2.
2. **Dự phòng** (nếu Newton không ổn định với 4-bar): `convert_mimic_joints_to_normal_joints=True`, rồi điều khiển `inner_*`/`pin_*` bằng phần mềm qua action term tuỳ biến (~20 dòng: `q_target = k·q_hip` với stiffness cao). Chạy được trên mọi backend.

Không chọn phương án "hàn cứng chân" — mất khả năng điều khiển hip.

Lưu ý khi đổi backend: contact offset (§5.2) và solver cũng phải cấu hình lại; đừng so sánh kết quả train giữa hai backend.

---

## 6. S0 — Smoke test asset (làm trước mọi thứ khác)

Không train gì ở bước này. Mục tiêu: chứng minh asset chạy đúng ý định thiết kế.

| # | Test | Pass |
|---|---|---|
| 1 | Spawn 1 robot ở `z = 0.10`, thả rơi, đợi 1 s | Đứng yên ở `z = 0.0899 ± 0.002`, không rung |
| 2 | Set `q_hip = −0.2, 0, +0.1`, đọc `inner`/`pin` | `inner = 2.5655·q ± 0.02`; `pin_R` **không** bị chặn (nếu chặn → lỗi §3.1) |
| 3 | Giữ thân cố định, đặt vận tốc bánh 10 rad/s | Bám trong 5%, không có dao động tần số cao |
| 4 | Đặt robot trên mặt dốc 10° | Không trượt khi `μ ≥ 0.6`; nếu trượt → kiểm tra friction/material |
| 5 | Đo `robot.data.joint_pos` sau 5 s giữ nguyên target | Sai số < 0.01 rad (kiểm tra stiffness) |
| 6 | Đo thời gian 1 step | ≥ 2000 FPS với 4096 env |

Nếu test 2 fail hoặc dao động → chuyển sang phương án phần mềm (§5.4) và lặp lại.

---

## 7. Đặc tả MDP

### 7.1 Observation

Policy **không** thấy `base_lin_vel` (robot thật không đo trực tiếp được) — chỉ critic thấy (asymmetric actor-critic).

| Nhóm | Term | Dim | Ghi chú |
|---|---|---|---|
| `policy` | `base_ang_vel` | 3 | noise ±0.2 `[A]` |
| | `projected_gravity` | 3 | noise ±0.05 `[A]` |
| | `generated_commands` | 3 | `(vx, vy, wz)`, `vy ≡ 0` |
| | `joint_pos_rel` (chỉ 2 hip) | 2 | bánh là continuous, vô nghĩa |
| | `joint_vel_rel` (4 khớp) | 4 | noise ±1.5 `[A]` |
| | `last_action` | 4 | |
| | **Tổng** | **19** | + history 5 frame = 95 nếu dùng stage 7 |
| `critic` | `policy` (19) + `base_lin_vel` (3) + `base_height` (1) + `payload_mass` (1) + `push_force` (3) + `friction` (1) | 28 | privileged |

`obs_groups = {"actor": ["policy"], "critic": ["critic"]}` — đúng cơ chế của `[A]`.

### 7.2 Action (4 chiều, hybrid)

| Term | Khớp | `scale` | Vì sao |
|---|---|---|---|
| `JointPositionActionCfg` | `hip_lower_L/R` | **0.10 rad** | Tầm khớp chỉ 0.35 rad; `[F]` dùng 1.25 sẽ bão hoà ngay |
| `JointVelocityActionCfg` | `wheel_L/R_joint` | **30 rad/s** | 30·0.0325 = 0.98 m/s, phủ command max 0.8 m/s; trùng `[F]` |

`use_default_offset=True` cho hip. Clip action vào `[-1, 1]` trước khi scale. `[T]` dùng 0.25 cho chân và 5.0 cho bánh — **không** copy vì robot khác tỉ lệ.

### 7.3 Command

- Train: `UniformVelocityCommandCfg`, `lin_vel_x=(-0.8, 0.8)`, `lin_vel_y=(0,0)`, `ang_vel_z=(-2.0, 2.0)`, resample 5 s.
- `rel_standing_envs = 0.25` (mặc định `[A]` là 0.02 — tăng lên vì yêu cầu "giữ vị trí" chiếm 1/4 bài toán).
- Eval: lưới rời rạc `vx ∈ {0, ±0.1, ±0.2, ±0.4, ±0.6, ±0.8}`, `wz ∈ {0, ±0.5, ±1, ±2}`.

Command "giữ vị trí" **không** dùng `UniformPoseCommandCfg`: term này resolve vị trí đích theo `root_pose` hiện tại từng bước, nên đích luôn bám theo robot và error ≈ 0 (vô dụng cho việc chống đẩy). Thay bằng reward tự viết (§7.4 #13) với mốc là `env_origins` — mỗi env có gốc riêng. Ở S4 đặt `pose_range={"x": (0,0), "y": (0,0)}` để robot spawn đúng mốc, không có sai số ban đầu.

### 7.4 Reward

Cột "Nguồn" ghi rõ copy từ đâu; weight là **per-step**, reward manager tự nhân `step_dt`.

| # | Term | func | Weight | Nguồn |
|---|---|---|---|---|
| 1 | track linear velocity | `track_lin_vel_xy_exp`, `std=0.5` | 1.0 | `[T]`, std `[A]` |
| 2 | track angular velocity | `track_ang_vel_z_exp`, `std=0.5` | 0.5 | `[T]` |
| 3 | không nhảy z | `lin_vel_z_l2` | −2.0 | `[T]` |
| 4 | không lắc roll/pitch | `ang_vel_xy_l2` | −0.05 | `[T]` |
| 5 | thân phẳng | `flat_orientation_l2` | −5.0 | `[T]` (`[F]`: −2.5) |
| 6 | giữ chiều cao | `base_height_l2`, target **0.09** | −10.0 | `[T]` (target của họ là 0.3) |
| 7 | mô-men | `joint_torques_l2` | −1e−5 | `[T]` |
| 8 | gia tốc khớp | `joint_acc_l2` | −2.5e−7 | `[T]` |
| 9 | thay đổi action | `action_rate_l2` | −0.01 | `[T]` |
| 10 | sát giới hạn khớp | `joint_pos_limits` | −1.0 | `[F]` |
| 11 | va chạm thân/chân | `undesired_contacts` (`threshold=1.0`) | −1.0 | `[T]` |
| 12 | ngã | `terminated_penalty` | **−200** | `[F]` (death cost cố định) |
| 13 | giữ vị trí | `hold_position_xy_l2` (tự viết, 3 dòng) | −2.0 | `[P]` — bật S1, tắt S2–S3, bật lại S4+ |
| 14 | đối xứng chân | `joint_mirror` (`q_L + q_R`) | −1.0 | `[T]`, optional |

Bỏ hẳn `feet_air_time` của `[T]`/`[A]` — robot không có bàn chân.

`hold_position_xy_l2`:

```python
def hold_position_xy_l2(env, asset_cfg=SceneEntityCfg("robot")):
    xy = env.scene[asset_cfg.name].data.root_pos_w.torch[:, :2] - env.scene.env_origins[:, :2]
    return torch.sum(xy**2, dim=1)
```

Quy tắc tune: một term phạt chỉ nên có cùng bậc độ lớn với term task ở sai số "điển hình" (0.1 m, 0.1 rad). Xem giá trị từng term trên TensorBoard, đừng đoán.

### 7.5 Termination

| Term | Cấu hình |
|---|---|
| `time_out` | 20 s |
| `illegal_contact` trên `base_link`, `threshold=1.0` | ngã |
| `bad_orientation`, `limit_angle=1.05` (60°) | ngã nghiêng |
| `root_height_below_minimum`, `0.05` | chui xuống sàn. **Chỉ đúng trên terrain phẳng** (hàm so với `z` thế giới) → bỏ ở S5, thay bằng `bad_orientation` |

### 7.6 Events / Domain randomization

| Event | Mode | Giá trị | Nguồn |
|---|---|---|---|
| `randomize_rigid_body_material` (bánh) | startup | static 0.3–1.0, dynamic 0.2–1.6 | `[T]` |
| `randomize_rigid_body_mass` (`base_link`) | startup | thêm `(−0.5, +2.0)` kg | `[T]`, mở rộng cho tải 2 kg |
| `randomize_rigid_body_com` (`base_link`) | startup | ±0.05 m (x,y), ±0.01 m (z) | `[T]`, `[A]` |
| `randomize_actuator_gains` | startup | ×0.8–1.2 | `[T]` |
| `apply_external_force_torque` | reset | ±10 N | `[T]` |
| `push_by_setting_velocity` | interval 10–15 s | ±0.5 m/s (x,y), S6 tăng ±1.0 | `[T]`, `[F]` |
| `reset_root_state_uniform` | reset | `x,y ±0.05`, yaw ±π, vận tốc ±0.1 | `[P]` |
| `reset_joints_by_scale` | reset | 0.9–1.1 | `[P]` |

Ghi chú API: Isaac Lab 3.0 dùng `mass_distribution_params` + `operation="add"` cho `randomize_rigid_body_mass` (không phải `mass_range` như 2.x). Kiểm tra signature trước khi code.

Không randomize: `link_density`, `scale` (asset đã cố định).

---

## 8. Curriculum 6 giai đoạn

| Stage | Mục tiêu | Terrain | Command | Randomization | Reward khác | Iter | Điều kiện qua |
|---|---|---|---|---|---|---|---|
| **S1** | Cân bằng tại chỗ | phẳng | `vx=wz=0` | mass ±0.05 kg | #13 bật | 300 | Sống 20 s, RMS pitch < 3°, trôi < 0.3 m |
| **S2** | Bám vận tốc | phẳng | `vx ±0.3` → `±0.8`, `wz ±2` | như S1 | tắt #13 | 1000 | RMSE < 0.2 m/s, không ngã > 5% |
| **S3** | Tải 0–2 kg | phẳng | như S2 | mass `(−0.1,+0.1)` → `(−0.5,+2.0)` kg; CoM ±0.05 | như S2 | 800 | Ngã < 2% ở 0/1/2 kg |
| **S4** | Chống đẩy + giữ vị trí | phẳng | 25% env `vx=wz=0` | push ±0.2 → ±0.5 m/s | #13 bật (weight −2.0) | 800 | Về trong 0.05 m sau < 2 s, ngã < 3% |
| **S5** | Dốc | dốc 0° → 15° | `vx ∈ [0, 0.4]` hướng lên | như S4 | #5 giảm dần (xem §8.1) | 800 | Đứng 60 s trôi < 0.15 m; đi 5 m ở 10° |
| **S6** | Tổng hợp | phẳng + dốc | đầy đủ | đầy đủ, push ±1.0 m/s | như S4 | 1000 | Toàn bộ §10 pass |

Ramp dùng `modify_env_param` / `modify_term_cfg` (S4 và S5) và `modify_reward_weight` (bật/tắt #13), không tạo env config riêng cho từng mức.

Kinh nghiệm từ `[T]`, `[F]`: đừng nhảy cóc S3. Policy học cân bằng "rỗng" ở S2 sẽ sụp hoàn toàn khi thêm 2 kg vì CoM cao gấp 1.2–1.8×.

### 8.1 Terrain dốc cho S5

Dùng `TerrainGeneratorCfg` với `HfInvertedPyramidSlopedTerrainCfg(slope_range=(θ, θ), platform_width=0.0, size=(20, 20), horizontal_scale=0.1)`: mỗi tile là một "bồn" 4 mặt phẳng nghiêng đều θ — vừa để đứng yên trên dốc, vừa để chạy lên dốc liên tục.

Spawn trên mặt dốc cần một reset event tự viết (~10 dòng), vì `reset_root_state_from_terrain` chỉ sample từ **flat patch**:

```
đặt robot tại (x0, y0) = (0.6, 0) trên mặt +x
z = 0.6·tan(θ) + 0.09
pitch = +θ (mũi hướng lên dốc), yaw ∈ [−30°, +30°]
```

Kiểm tra dấu của `pitch` ở S0 test 4 trước khi tin.

Phương án rẻ hơn (làm trước): chạy 3 lần riêng với mặt phẳng nghiêng cố định 0°/8°/12°; nếu kết quả 12° ổn thì không cần terrain generator phức tạp.

**Phải sửa reward khi lên dốc.** `flat_orientation_l2` phạt thân lệch khỏi phương thẳng đứng, nhưng trên dốc thì thân *nên* nghiêng theo pháp tuyến mặt dốc. Giữ nguyên weight −5.0 ở S5 sẽ dạy policy sai. Cách xử lý:

- S5: dùng `modify_reward_weight` giảm #5 về 0 trong 100 iter đầu của stage.
- Giữ `ang_vel_xy_l2` (#4) để chặn dao động lắc.
- #6 `base_height_l2`: trên địa hình dốc phải truyền `sensor_cfg` (RayCaster) để target bám mặt đất, nếu không nó so với `z` tuyệt đối và sai theo độ cao terrain. Nếu ngại thêm sensor: đặt weight #6 = 0 ở S5.

Nếu muốn policy **đứng vuông góc với mặt dốc** (thân song song mặt dốc) thay vì thẳng đứng, thì giữ #5 nhưng đổi sang reward so với pháp tuyến terrain — phức tạp hơn, chỉ làm nếu test S5 cho thấy cần.

---

## 9. Cấu hình PPO

Khởi tạo từ `[A]` (ANYmal-D), chỉnh cho robot nhỏ:

```python
RslRlOnPolicyRunnerCfg(
    num_steps_per_env=24,          # [A]
    max_iterations=2000,           # [A] rough; ta chia theo stage
    save_interval=50,
    obs_groups={"actor": ["policy"], "critic": ["critic"]},
    actor=RslRlMLPModelCfg(hidden_dims=[128,128,128], activation="elu",
                           distribution_cfg=RslRlMLPModelCfg.GaussianDistributionCfg(init_std=1.0)),
    critic=RslRlMLPModelCfg(hidden_dims=[128,128,128], activation="elu"),
    algorithm=RslRlPpoAlgorithmCfg(
        clip_param=0.2, entropy_coef=0.005, num_learning_epochs=5,
        num_mini_batches=4, learning_rate=1e-3, schedule="adaptive",
        gamma=0.99, lam=0.95, desired_kl=0.01, max_grad_norm=1.0,
    ),
)
```

| Tham số | Giá trị | Lý do |
|---|---|---|
| `num_envs` | 4096 | `[A]`; robot 4 DOF nên rất nhẹ |
| `hidden_dims` | `[128,128,128]` | `[A]` flat; obs chỉ 19 chiều |
| `gamma=0.99` | giữ | horizon hiệu dụng ~100 bước = 1.0 s ở 100 Hz — đủ cho phản xạ đẩy |
| symmetry augmentation | bật nếu đã sửa §3.1 | `RslRlSymmetryCfg` của `[A]`; L/R đối xứng |

Nếu S1 không hội tụ sau 300 iter: kiểm tra (a) `damping` bánh, (b) contact offset, (c) reward #6 (chiều cao) có đang phạt nhầm không.

---

## 10. Ma trận đánh giá

Chạy `play.py --headless` với `play_mode()` (tắt push, terrain 5×5) rồi script eval riêng cho từng ô. 200 episode/ô, báo cáo mean ± 95% CI.

| Yêu cầu | Test | Ngưỡng pass `[P]` |
|---|---|---|
| Cân bằng | đứng 60 s, không command | RMS pitch < 2°, trôi < 0.10 m, 0 ngã |
| Tải | 0 / 1 / 2 kg × (đứng + `vx` 0.2/0.5) | ngã < 2%, RMSE vận tốc < 0.15 m/s |
| Nhiều tốc độ | lưới `vx`, `wz` | RMSE < 0.15 m/s và < 0.3 rad/s |
| Chống đẩy | Δv 0.5 m/s theo 4 hướng, command = 0 | về ≤ 0.05 m trong < 2 s, 0 ngã |
| Đứng trên dốc | 5° / 10° / 15°, 60 s | trôi < 0.15 m, không trượt bánh |
| Lên dốc | 10°, `vx = 0.3`, 5 m | hoàn thành, sai số vận tốc < 0.1 m/s |
| Biên an toàn | đẩy tới khi ngã | chịu ≥ 1.0 m/s ở 0 kg, ≥ 0.7 m/s ở 2 kg |

Ghi thêm 3 đại lượng chẩn đoán mỗi lần eval: công suất trung bình bánh, thời gian bão hoà mô-men (%), RMS `action_rate`. Nếu bão hoà > 10%, policy đang dựa vào torque không có thật.

---

## 11. Sim-to-real

| Hạng mục | Việc làm |
|---|---|
| Tần số | policy 100–200 Hz trên MCU; low-level 500 Hz–1 kHz |
| Actuator | Dùng `DCMotorCfg` cho bánh (bão hoà theo `τ_max`, `ω_max`), `DelayedPDActuatorCfg` cho hip (trễ 1–2 bước) |
| Trễ | Randomize 0–2 policy step ở S6; đo trễ thật để chọn cận trên |
| Encoder | Bias ±0.01 rad (hip), nhiễu ±0.05 rad/s (bánh) |
| IMU | Nhiễu như `[A]` (`ang_vel ±0.2`, `gravity ±0.05`); xác nhận trục IMU khớp `base_link` |
| Ước lượng vận tốc | Policy **không** dùng `base_lin_vel`; trên robot dùng encoder bánh + IMU để ước lượng |
| An toàn | PD balancer kiểu Upkie làm fallback; cắt motor khi nghiêng > 25°; clamp tốc độ bánh ≤ 40 rad/s |
| Export | ONNX, đúng thứ tự obs, normalize giống trong train |
| Kiểm tra | So sánh 30 s rollout sim vs thật ở `vx=0, 0.2`; nếu lệch > 20% → hiệu chỉnh `damping`/`armature` trước |

Nếu sau S6 policy vẫn không robust với tải: thêm **S7 teacher-student** (history encoder 5 frame, như TRON1/DreamWaQ). Chỉ làm khi cần, vì nó tăng gấp đôi công đoạn train.

---

## 12. Rủi ro & câu hỏi mở

| # | Rủi ro | Mức | Xử lý |
|---|---|---|---|
| 1 | Tải 2 kg = 3.3× khối lượng robot; `τ_max` bánh 2 N·m chỉ đủ nếu CoM tải trong ±0.04 m | **Cao** | Chốt vị trí tải trước khi train; nếu vượt → đổi motor bánh |
| 2 | Mimic 4-bar: chỉ Newton giải được (schema `NewtonMimicAPI`); trên PhysX sẽ không ràng buộc | Cao | S0 test 2; fallback phần mềm (§5.4) |
| 3 | Hip chỉ 0.35 rad → gần như không có quyền điều khiển CoM | Trung bình | Chấp nhận cân bằng bằng bánh; đừng kỳ vọng hip "đỡ" tải |
| 4 | Tỉ lệ robot nhỏ vs mặc định PhysX (contact offset 20 mm) | Cao | §5.2, bắt buộc |
| 5 | Track 0.1385 m → góc lật ngang tĩnh giảm từ ~45° (không tải) xuống ~29° (tải 2 kg ở đỉnh thân) | Trung bình | Hạ CoM tải; randomize roll; test 15° dốc nghiêng ngang |
| 6 | `pin_R`/`inner` limit chặn cơ cấu | Cao | Sửa §3.1 trước S0 |
| 7 | `τ_max`/`ω_max` đang là placeholder, có thể sai 5× | **Cao** | §4 trước khi tin kết quả |
| 8 | Không có cảm biến mô-men trên robot thật | Thấp | Policy chỉ dùng vị trí/vận tốc — đã thiết kế vậy |

Câu hỏi cần bạn trả lời để hoàn thiện kế hoạch:

1. Datasheet (hoặc model) servo hip và BLDC bánh: `τ_max`, `ω_max`, KV, tỉ số truyền, encoder.
2. MCU điều khiển gì, chạy được bao nhiêu Hz, có đủ chỗ cho MLP 19→128→128→128→4 không?
3. Khoang chứa tải: kích thước, vị trí, vật liệu tải (mật độ ~2000 kg/m³?).
4. Bánh: vật liệu lốp, có slip-ring cho động cơ bánh không.
5. IMU: model, hướng gắn, tần số.

---

## 13. Cấu trúc code đề xuất

```
source/mipi_rl/mipi_rl/
  assets/mipi.py                      # ArticulationCfg + spawn USD
  tasks/locomotion/mipi_env_cfg.py     # MDP dùng chung
  tasks/locomotion/flat_env_cfg.py     # S1–S4
  tasks/locomotion/slope_env_cfg.py    # S5
  tasks/locomotion/agents/rsl_rl_ppo_cfg.py
  tasks/locomotion/mdp/rewards.py      # hold_position_xy_l2
  tasks/locomotion/mdp/events.py       # reset trên dốc
scripts/
  eval_matrix.py                       # §10
```

Lệnh:

```bash
isaaclab.bat -p scripts\reinforcement_learning\rsl_rl\train.py --task MIPI-Balance-Flat-v0 --headless
isaaclab.bat -p scripts\reinforcement_learning\rsl_rl\play.py  --task MIPI-Balance-Flat-Play-v0 --checkpoint <path>
```

---

## 14. Thứ tự thực hiện

1. Sửa 3 lỗi limit trong `mipi_robot.urdf` (§3.1). **Không** đổi gì khác.
2. Convert URDF→USD, chỉnh contact offset, chạy S0 (6 test).
3. Điền bảng §4 (hoặc đánh dấu rõ "placeholder" và chấp nhận rủi ro #7).
4. Dựng env S1, train 300 iter. Nếu không đứng được → dừng, sửa sim chứ không sửa reward.
5. Chạy S2 → S6, eval theo §10 sau mỗi stage.

---

## 15. Tài liệu tham khảo

**Isaac Lab / Isaac Sim (local: `D:\isaaclab`, version 3.0.0; `D:\isaacsim`, 6.2.0)**

- Task velocity gốc: `source/isaaclab_tasks/isaaclab_tasks/core/velocity/velocity_env_cfg.py`
- PPO ANYmal-D: `.../config/anymal_d/agents/rsl_rl_ppo_cfg.py`
- Actuators: `docs/source/concepts/actuators.rst`
- Import asset: `docs/source/how-to/import_new_asset.rst`
- Curriculum: `docs/source/how-to/curriculums.rst` (`modify_reward_weight`, `modify_env_param`, `modify_term_cfg`)
- Terrain: `source/isaaclab/isaaclab/terrains/height_field/hf_terrains_cfg.py`
- URDF converter: `source/isaaclab/isaaclab/sim/converters/urdf_converter_cfg.py`

**Project**

- https://github.com/DDTRobot/DDT_Lab
- https://github.com/jaykorea/Isaac-RL-Two-wheel-Legged-Bot
- https://codeberg.org/upkie/ppo_balancer (thay cho bản GitHub đã archive)
- https://github.com/upkie/upkie
- https://github.com/clearlab-sustech/Wheel-Legged-Gym
- https://github.com/zhaozijie2022/LocoWheeledLegged
- https://github.com/ShengqianChen/DreamWaQ_Go2W
- https://github.com/limxdynamics/tron1-rl-deploy-python

**Paper**

- Ascento: https://arxiv.org/abs/2005.11435
- Biped under unsensed dynamic loads: https://arxiv.org/pdf/2204.04340
- Push-recovery curriculum: https://www.fabioruggiero.name/web/files/Papers/C69.pdf
- Armless wheeled-biped fall recovery: https://arxiv.org/pdf/2606.14270v1
