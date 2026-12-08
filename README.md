# Weldcom — ROKAE SR5 và ABB IRB 1520ID

Mã nguồn, mô hình, báo cáo và kết quả mô phỏng hai robot cho bài toán lập quỹ đạo hàn với **ROS 2 Jazzy, MoveIt 2/KDL và MuJoCo**.

| Robot | Nội dung | Hướng dẫn |
|---|---|---|
| ROKAE SR5-5/0.9C | Động học thuận/nghịch, Jacobian, hàn thẳng và chữ V, ROS 2–MuJoCo, quét camera, động lực học và báo cáo LaTeX/PDF | [README ROKAE](rokae_sr5/README.md) · [ROS 2–MuJoCo](rokae_sr5/simulation/mujoco/README_VI.md) |
| ABB IRB 1520ID-4/1.5 | FK/D-H/Jacobian, IK bán giải tích và IK số đối chiếu KDL, đường hàn chữ V, MuJoCo, ROS 2 action và RViz | [README ABB](abb_irb1520id/README.md) · [Tính toán theo SR5](abb_irb1520id/kinematics/README_VI.md) |

## Cấu trúc

```text
weldcom/
├── rokae_sr5/
│   ├── forward_kinematics/
│   ├── trajectory/tee/ và trajectory/v_path/
│   ├── simulation/mujoco/, simulation/ros2/, simulation/camera/
│   ├── dynamics/
│   ├── bao_cao/                 # Mã LaTeX, hình và PDF báo cáo
│   ├── project_report/
│   └── reference_results/       # Kết quả tham khảo đã lưu
├── abb_irb1520id/
│   ├── assets/                 # URDF/STL cộng đồng và giấy phép
│   ├── kinematics/             # FK, D-H, Jacobian, IK và kiểm chứng
│   ├── output/pdf/             # Báo cáo tính toán ABB
│   ├── plan.cpp, simulate.py, ros_trajectory.py
│   └── reference_results/
├── run_rokae.sh
├── requirements-simulation.txt
└── IMPORT_NOTES.md
```

## Chuẩn bị môi trường

Môi trường tham chiếu: Ubuntu 24.04, ROS 2 Jazzy, Python 3.12. Sau khi cài ROS 2 Jazzy và cấu hình kho ROS:

```bash
sudo apt install git build-essential cmake python3-venv python3-numpy python3-scipy python3-matplotlib python3-yaml ros-jazzy-moveit ros-jazzy-xacro ros-jazzy-rviz2 ros-jazzy-robot-state-publisher ros-jazzy-joint-state-publisher ros-jazzy-control-msgs

# Thực hiện từ thư mục gốc weldcom sau khi clone
/usr/bin/python3 -m venv --system-site-packages .venv-ros-mujoco
.venv-ros-mujoco/bin/python -m pip install -r requirements-simulation.txt
export MUJOCO_PYTHON="$PWD/.venv-ros-mujoco/bin/python"

# ROKAE và bộ sinh phôi: tải đúng các phiên bản đã khóa
/usr/bin/python3 rokae_sr5/fetch_sources.py
/usr/bin/python3 -m venv rokae_sr5/.venv-cad
rokae_sr5/.venv-cad/bin/python -m pip install 'cadquery==2.8.0' scipy
```

Không đưa môi trường Python, tệp biên dịch, log và cảnh sinh tự động vào Git. Các kết quả lịch sử được giữ riêng trong `reference_results/`; lần chạy mới tạo `generated/` và `results/` tại từng ví dụ.

## Chạy ABB

[Báo cáo động học ABB](abb_irb1520id/output/pdf/ABB_IRB1520ID_Dong_hoc_va_mo_phong.pdf) · [Ảnh động](abb_irb1520id/reference_results/kinematics/abb_welding_simulation.gif) · [Kết quả FK/IK](abb_irb1520id/reference_results/kinematics/validation.json)

```bash
# Tính FK/IK, lập lại đường hàn và chạy mô phỏng như quy trình SR5
bash abb_irb1520id/kinematics/run.sh --replan

# Chỉ chạy vật lý, tự lập quỹ đạo nếu chưa có dữ liệu
bash abb_irb1520id/run.sh

# Xem MuJoCo độc lập, chạy lặp lại
bash abb_irb1520id/view.sh --rate 2

# ROS 2 gửi lệnh; MuJoCo và RViz hiển thị cùng trạng thái đo
bash abb_irb1520id/run_ros.sh --view --rviz --rate 2 --keep-open
```

## Chạy ROKAE

```bash
# Tự tính quỹ đạo chữ V nếu thiếu, chạy vật lý và xuất báo cáo kiểm tra
bash run_rokae.sh

# Xem MuJoCo độc lập
bash run_rokae.sh --view --rate 2

# ROS 2 action điều khiển MuJoCo
bash rokae_sr5/simulation/mujoco/run_ros.sh --view --rate 2

# Bài hàn thẳng trên phôi T và phần động lực học
bash rokae_sr5/trajectory/tee/run.sh
.venv-ros-mujoco/bin/python rokae_sr5/dynamics/compare.py
```

ROKAE dùng ROS domain 90; ABB dùng domain 91. Khi mở nhiều terminal, thiết lập cùng domain cho các thành phần của cùng robot. Chỉ chạy một nguồn phát `/joint_states` trong một domain khi quan sát qua RViz.

## Kết quả và giới hạn

- [Báo cáo ROKAE PDF](rokae_sr5/bao_cao/main.pdf) và [nguồn LaTeX](rokae_sr5/bao_cao/main.tex).
- [Kết quả tham khảo ROKAE](rokae_sr5/reference_results/) và [ABB](abb_irb1520id/reference_results/).
- ABB đã kiểm tra 2.571 tư thế IK, 15.420 mẫu nội suy và chạy chu kỳ khoảng 128,406 giây mô phỏng. Luồng ROS 2 action và trạng thái đo dùng cho RViz đã được kiểm tra.
- Dữ liệu khối lượng, quán tính và mômen ABB là **ước lượng mô phỏng**, chưa được ABB xác nhận. Tham số quán tính ROKAE cũng chưa được xác nhận với phần cứng cụ thể. Sai số mô phỏng không đại diện độ chính xác robot thật.
- Hình học mỏ, camera và đồ gá là mô hình minh họa. Đây là mô phỏng chuyển động/cơ học; chưa mô phỏng hồ quang, nhiệt và kim loại nóng chảy.

## Nguồn và giấy phép

- Mô hình ROKAE và bộ sinh phôi được khóa phiên bản trong [rokae_sr5/sources.json](rokae_sr5/sources.json); script `fetch_sources.py` tải kèm giấy phép của nguồn.
- URDF/STL ABB lấy từ [work-r-labs/robots](https://github.com/work-r-labs/robots), kèm [giấy phép](abb_irb1520id/assets/LICENSE) và [nguồn/phiên bản đã dùng](abb_irb1520id/reference_results/sources.json).
- Xem [ghi chú nhập dự án](IMPORT_NOTES.md). Repository này không thay đổi repository đồ án ROKAE cũ.
