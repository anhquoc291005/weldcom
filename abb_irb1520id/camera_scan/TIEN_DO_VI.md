# Tiến độ quét camera bán cầu — ABB IRB 1520ID (13/12/2026)

Repo: `~/weldcom`, nhánh `feature/abb-camera-hemisphere-scan` (chưa push). Kế hoạch gốc: `KE_HOACH_GOC.md`.

## Chạy demo nhanh (2 vòng, 28 điểm)

Từ thư mục gốc `~/weldcom`:

```bash
# Mở MuJoCo viewer (gương /joint_states đo được) + RViz, giữ cửa sổ đến khi Ctrl+C
bash abb_irb1520id/camera_scan/demo_quick.sh

# Không mở cửa sổ
bash abb_irb1520id/camera_scan/demo_quick.sh --headless

# Đổi vòng, ví dụ alpha 45° và 60°
bash abb_irb1520id/camera_scan/demo_quick.sh --rings "[45, 60]"
```

Mặc định: R = 328 mm, α = 15° và 30° (10 + 18 = 28 điểm), camera nhìn về O = [0.88, 0, 0.630] m (tâm mặt trên bàn).
Kết quả chạy headless ngày 13/12: **28/28 điểm có IK hợp lệ, 28/28 điểm được chụp (timer mô phỏng), robot về home**.
Thời gian thực thi khoảng 78 s (chuyển động 36 s, chờ ổn định 28 s, thu ảnh giả lập 11 s). Sai số vị trí camera lúc chụp < 0,15 mm.

Luồng điều khiển: MoveIt 2 (IK giải tích + KDL nhiều seed, va chạm, kỳ dị; đoạn nối Pilz PTP, dự phòng OMPL; TOTG với gia tốc giả định)
→ `move_group /execute_trajectory` → `FollowJointTrajectory` → `joint_trajectory_controller` (ros2_control)
→ plugin `abb_mujoco_hardware/MujocoSystem` (mj_step, PD + bù trọng lực) → `/joint_states` đo được.
Khi có robot thật: giữ MoveIt và controller, thay `<plugin>` trong thẻ `<ros2_control>` của URDF bằng driver ABB (abb_ros2/EGM).

Viewer MuJoCo trong demo chỉ **sao chép** góc khớp đo được để vẽ. Vật lý chạy trong plugin ros2_control.
Kết quả mỗi lần chạy nằm trong một thư mục mới `camera_scan/results/demo_quick_<thời gian>/`.

## Đã làm

- Gá camera proxy (Zivid 2+ MR60 tham chiếu, 1 kg, giả định) thay mỏ hàn, có link `camera_optical` và nhóm SRDF `abb_camera`.
- J5 dùng ±135° (17/12/2026) theo product spec ABB 3HAC090443 Rev. E. Commit 582c5b4 từng đặt −90..+135° theo brochure cũ. Kết quả trong `results/` và `reference_results/` tính trước ngày này vẫn dùng −90..+135°.
- Sinh 118 điểm (10/18/26/30/34), dựng pose nhìn về tâm và thử roll; IK nhiều nghiệm; phân loại va chạm, khoảng hở và kỳ dị.
- Chọn chuỗi nghiệm bằng đồ thị/DP. Đi zig-zag giữa các vòng. Mọi đoạn nối được kiểm tra dày.
- Hệ thống đầy đủ (`run_scan.sh`) chạy R = 328 mm ngày 11/12: 118 yêu cầu, 100 lập được và chụp được trong MuJoCo, 18 `ik_search_failed` (phía xa bàn, φ ≈ 0°).
  Theo camera tham chiếu, chỉ 28 điểm (vòng 15° và 30°) cho ảnh trong khoảng đo 0,30–1,10 m. Các vòng 45–75° quá gần hoặc nhìn quá xiên.
- 37 test pytest đạt (`tests/`), kể cả kiểm tra hồi quy planner hàn chữ V cũ.

## Còn dở

- Chạy chính thức phương án thay thế R = 450 mm (`config/scan_alt_r450.yaml`) bị gián đoạn khi tắt máy. Bản chạy thử lập được 114/160 điểm, chưa chạy trong sim.
- README_VI.md đầy đủ, bảng so sánh R = 328 và R = 450, đưa kết quả tham chiếu vào git.
- Plugin MuJoCo chưa ghi được `hardware_report.json` khi tắt (đếm va chạm/bão hòa mômen trong vật lý).
- Chưa chạy RViz/viewer có cửa sổ trong lần kiểm tra tự động (chỉ chạy headless). Viewer đã mở được trên DISPLAY :1.
