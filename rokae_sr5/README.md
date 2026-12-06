> Đây là phần ROKAE trong repository tổng hợp **weldcom**. Để cài chung môi trường và chạy các lệnh từ gốc repository, xem [README gốc](../README.md). Phần ROS 2–MuJoCo mới có tại [simulation/mujoco/README_VI.md](simulation/mujoco/README_VI.md). Các lệnh bên dưới được thực hiện từ thư mục `rokae_sr5`.

# Đồ án 1 – Tính toán động học và mô phỏng robot ROKAE SR5-5/0.9C bám đường hàn

## Bài toán của đồ án

Cho trước một dãy điểm trên đường hàn theo thứ tự di chuyển và hướng mỏ tại từng điểm. Cần xác định **sáu góc khớp của robot theo thời gian** để đầu mỏ đi dọc đường hàn, giữ hướng và khoảng cách yêu cầu với phôi, đồng thời đạt tốc độ đặt. Quỹ đạo khớp phải liên tục, nằm trong giới hạn chuyển động của robot và tránh va chạm với phôi, bàn gá cũng như giữa các khâu.

| Thành phần | Nội dung |
|---|---|
| Đầu vào | Tọa độ các điểm hàn và hướng mỏ trong hệ đế robot, khoảng cách từ đầu mỏ đến đường hàn, quy luật tốc độ, mô hình robot và vị trí phôi. |
| Phương pháp | Từ đường hàn, tính vị trí và hướng cần đạt của điểm công tác ở đầu mỏ (TCP) tại từng thời điểm. Trong ROS 2, dùng MoveIt 2 với bộ giải động học nghịch KDL để tìm sáu góc khớp cho mỗi mẫu, lấy nghiệm trước làm giá trị khởi tạo cho mẫu kế tiếp. |
| Đầu ra và kiểm chứng | Xuất dãy `(t, q₁, q₂, q₃, q₄, q₅, q₆)`. Dùng động học thuận để kiểm tra sai số vị trí và hướng của mỏ, dùng ma trận Jacobi để tính tốc độ TCP, rồi kiểm tra giới hạn góc khớp và va chạm dọc quỹ đạo. |

**Bài thử chính** là đường hàn thẳng dài 117,4 mm trên phôi chữ T. Mỏ giữ nguyên hướng, cách đường hàn 5 mm, tăng tốc từ trạng thái nghỉ đến tốc độ đỉnh 5 mm/s rồi giảm tốc về 0 ở cuối đường. Quỹ đạo thu được gồm 882 mẫu trong 44,025 s. [Xem cách tính và kết quả ở mục 3.3 của báo cáo](bao_cao/chuong/3-3-han-thang.tex).

Đồ án dùng RViz để quan sát chuyển động của robot. Với bài thử đường hàn chữ V, MuJoCo mô phỏng robot bám quỹ đạo khớp dưới tác dụng của trọng lực. Phần camera gắn trên mặt bích là bài toán mở rộng về lập quỹ đạo quan sát các vị trí cần hàn.

## Cấu trúc

[Báo cáo PDF](bao_cao/main.pdf) · [Mã LaTeX](bao_cao/main.tex) · [Chương 3 — Mô phỏng robot](bao_cao/chuong/mo-phong.tex)

| Thư mục | Các tệp chính và chức năng |
|---|---|
| `forward_kinematics/` | `fk.py` tính tư thế mặt bích, TCP và Jacobian hình học từ URDF. `fk_symbolic.py` tính ma trận D–H ở dạng ký hiệu. `draw_standard_dh.py` tính theo DH tiêu chuẩn và so sánh với URDF. |
| [`image/`](image/README.md) | Hình cấu tạo, sơ đồ trục D–H và minh họa chiều quay khớp 1. |
| `ik ( demo)/` | `tee.cpp` và `v_path.cpp` gọi MoveIt 2/KDL, kiểm tra giới hạn khớp và va chạm, xuất nghiệm IK theo thời gian. CMake của từng ví dụ biên dịch tệp tương ứng. |
| `trajectory/tee/` | Tạo phôi chữ T và quỹ đạo hàn thẳng. |
| `trajectory/v_path/` | Tạo phôi tấm và quỹ đạo hai đoạn chữ V. Trong mỗi ví dụ, `prepare_robot.py` tạo mô hình có mỏ, `prepare_workpiece.py` tạo phôi và các tư thế đích, `analyze.py` kiểm tra kết quả. |
| [`dynamics/`](dynamics/README_VI.md) | Tính M, C, g, mômen sáu khớp bằng Lagrange độc lập, đối chiếu MuJoCo cho robot trần/mỏ/camera và các quỹ đạo hàn; hướng dẫn từng bước ở Chương 4. |
| `simulation/mujoco/` | Dựng mô hình vật lý, điều khiển sáu khớp theo quỹ đạo chữ V, đo sai số bám và hiển thị robot. |
| `simulation/camera/` | Dựng cảnh camera gắn trên mặt bích, giải IK cho tư thế quan sát, mô phỏng dừng chụp và xuất các điểm chụp. |

## Chuẩn bị

Chạy các lệnh dưới đây từ thư mục chứa README. Môi trường tham chiếu là Ubuntu 24.04, ROS 2 Jazzy và Python 3.12. Sau khi cài ROS 2 Jazzy và cấu hình kho gói ROS, cài các phụ thuộc:

```bash
sudo apt install git build-essential cmake python3-venv python3-numpy python3-scipy python3-matplotlib python3-yaml ros-jazzy-moveit ros-jazzy-xacro ros-jazzy-rviz2 ros-jazzy-robot-state-publisher
python3 fetch_sources.py

/usr/bin/python3 -m venv .venv-cad
.venv-cad/bin/python -m pip install 'cadquery==2.8.0' scipy

/usr/bin/python3 -m venv .venv-mujoco
.venv-mujoco/bin/python -m pip install 'mujoco==3.12.0' numpy matplotlib
export MUJOCO_PYTHON="$PWD/.venv-mujoco/bin/python"
```

`fetch_sources.py` tải mô hình và mesh từ [ROKAE](https://github.com/RokaeRobot/rokae_ros2), cùng bộ sinh phôi T từ [Weldment Dataset](https://github.com/RoboticsNetworkTrieste/weldment-dataset). Hai mã commit được cố định trong `sources.json`. Các script ROS dùng Python hệ thống. CadQuery và MuJoCo dùng môi trường riêng.

## 1. Tạo quỹ đạo và giải động học nghịch

```bash
bash trajectory/tee/run.sh
bash trajectory/v_path/run.sh
```

Mỗi lệnh dựng robot và phôi, sinh tư thế đích, biên dịch bộ giải, chạy IK rồi đối chiếu FK và Jacobian. Dùng `--regenerate` sau khi đổi hình học phôi hoặc quy luật thời gian trong `prepare_workpiece.py`.

| Tệp trong từng ví dụ | Nội dung |
|---|---|
| `generated/targets.csv` | Thời gian (s), vị trí TCP trong hệ world (m), hướng mỏ dạng quaternion theo thứ tự qx, qy, qz, qw. |
| `results/trajectory.csv` | Thời gian (s) và sáu góc khớp (rad). |
| `results/fk.csv`, `results/jacobian.csv` | Tư thế tính lại và Jacobian tại các mẫu. |
| `results/summary.json` | Số mẫu, thời lượng, sai số, số lần vi phạm giới hạn hoặc va chạm. |

Mỏ hàn minh họa có TCP cách mặt bích 0,18 m theo trục z cục bộ. Đường chữ V dùng luật bậc năm trên từng nhánh, tốc độ đỉnh 5 mm/s và dừng 0,6 s tại đỉnh V.

## 2. Tính động học thuận riêng

Sau khi chạy ví dụ chữ V, truyền sáu góc theo độ:

```bash
/usr/bin/python3 forward_kinematics/fk.py 0 30 -60 0 -90 0
```

Với cấu hình này, vị trí mặt bích trong hệ đế xấp xỉ (643,301 mm, 136,000 mm, 595,910 mm). Chương trình in riêng ma trận tư thế mặt bích, tư thế TCP và Jacobian tại TCP. Sau khi chạy ví dụ phôi T, dùng `/usr/bin/python3 forward_kinematics/draw_standard_dh.py` để kiểm chứng bảng DH và xuất hình các hệ trục.

Để in ma trận thuần nhất từ hệ đế D–H đến hệ mặt bích ở dạng ký hiệu, cài gói `python3-sympy` nếu cần và chạy:

```bash
/usr/bin/python3 forward_kinematics/fk_symbolic.py
```

`fk_symbolic.py` dùng cách gán trục trong [sơ đồ D–H của đồ án](image/hinh_2_2_1_dh.svg). Các góc khớp theo chiều dương của URDF nên hàng 2 dùng `beta - q_2`. Khi thay số, dùng radian cho góc, giữ dấu các tham số D–H và dùng cùng một đơn vị chiều dài.

## 3. Mô phỏng và hiển thị

Hai ảnh chụp dưới đây dùng cùng bộ góc khớp `[0, 30, -60, 0, -90, 0]` theo độ.

| ROS 2 / RViz | MuJoCo |
|---|---|
| ![SR5 trong RViz](bao_cao/hinh/03-mo-phong/3.1-ros2/hinh-3-1-mo-hinh-urdf.png) | ![SR5 trong MuJoCo](bao_cao/hinh/03-mo-phong/3.2-mujoco/hinh-3-2-mo-hinh-mjcf.png) |

Mở mô hình ROS 2 sau khi chạy `fetch_sources.py` và cài gói `ros-jazzy-joint-state-publisher`:

```bash
source /opt/ros/jazzy/setup.bash
ros2 launch "$PWD/simulation/ros2/robot_only.launch.py"
```

Sau khi tạo dữ liệu của ví dụ chữ V, các lệnh sau mở mô hình SR5 trong MuJoCo và tính lại vận tốc TCP ở mẫu 501 của báo cáo:

```bash
"$MUJOCO_PYTHON" simulation/mujoco/build_model.py
"$MUJOCO_PYTHON" simulation/mujoco/robot_only.py
/usr/bin/python3 forward_kinematics/velocity_example.py --sample 501
```

```bash
# Bám toàn bộ quỹ đạo chữ V bằng MuJoCo
bash simulation/mujoco/run.sh

# Mở giao diện xem chuyển động nếu có màn hình
bash simulation/mujoco/view.sh --rate 4

# Xem quỹ đạo IK trong RViz
bash trajectory/v_path/view.sh
```

Kết quả bám quỹ đạo được ghi vào `simulation/mujoco/results/tracking_summary.json`. Sau khi chạy cả hai ví dụ hàn và dựng cảnh MuJoCo, chạy mô phỏng camera:

```bash
bash simulation/camera/run.sh --part all
```

Mỗi phôi có một thư mục kết quả riêng trong `simulation/camera/results/`. Tệp `camera_waypoints.csv` chứa tư thế camera tại thời điểm chụp, với quaternion theo thứ tự qw, qx, qy, qz. Camera và gá lắp là mô hình giả định của đồ án.



## Tính động lực học và so sánh giải tích

Đã bổ sung [Chương 4](bao_cao/chuong/dong-luc-hoc.tex) và [bản hướng dẫn riêng](dynamics/report/main.pdf): tham số khâu, Jacobi tâm khối, năng lượng, ma trận M, hạng Coriolis/ly tâm, trọng lực, tải dụng cụ, giảm chấn và armature. Có ví dụ thay số từng bước, bảng CSV để điền kết quả tính tay và kiểm chứng toàn bộ quỹ đạo hàn T/V.

```bash
.venv-mujoco/bin/python dynamics/calculate.py --model torch
.venv-mujoco/bin/python dynamics/compare.py
```

Xem [cách nhập góc, vận tốc, gia tốc và lực ngoài](dynamics/README_VI.md). Bộ dữ liệu đã đóng gói để chạy không cần mesh hoặc ROS; kết quả là kiểm chứng mô hình, chưa phải đo mômen trên robot thật.
