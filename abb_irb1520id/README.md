# ABB IRB 1520ID — Động học và mô phỏng hàn

Tính động học thuận (FK), động học ngược (IK), Jacobian và mô phỏng robot **ABB IRB 1520ID-4/1.5** bám đường hàn chữ V bằng **ROS 2 Jazzy, MoveIt 2/KDL và MuJoCo**. Phần tính toán được xây dựng theo quy trình kiểm chứng của ROKAE SR5 trong cùng repository.

[Báo cáo PDF tiếng Việt](output/pdf/ABB_IRB1520ID_Dong_hoc_va_mo_phong.pdf) · [Công thức và mã FK/IK](kinematics/README_VI.md) · [Kết quả kiểm chứng](reference_results/kinematics/validation.json) · [Hướng dẫn cài môi trường](../README.md#chuẩn-bị-môi-trường)

![ABB IRB 1520ID bám đường hàn chữ V, phát nhanh khoảng 8 lần](reference_results/kinematics/abb_welding_simulation.gif)

Ảnh động dựng từ góc khớp đo được trong mô phỏng vật lý. Đường V có thời gian chuyển động 128,406 s; phép thử giữ tư thế cuối thêm 1 s. Mỏ giữ hướng xuống, tốc độ TCP đỉnh 5 mm/s.

## Nội dung đã triển khai

| Thành phần | Cách thực hiện |
|---|---|
| Động học thuận | Tích ma trận biến đổi từ URDF và bộ tính D–H tiêu chuẩn độc lập; tính riêng flange và TCP. |
| Jacobian | Jacobian hình học tại TCP; đối chiếu với sai phân trung tâm và MuJoCo. |
| IK bán giải tích | Rút bài toán về một ẩn q6, giải các nhánh vai/khuỷu rồi tìm nghiệm bằng Brent; kiểm tra lại FK và giới hạn khớp. |
| IK số độc lập | Jacobian/SVD có damping, giảm bước và giới hạn khớp; dùng để đối chiếu với IK bán giải tích và KDL. |
| Lập đường hàn | MoveIt/KDL giải 2.571 pose; kiểm tra giới hạn, tự va chạm, va chạm với bàn/phôi và 15.420 mẫu nội suy. |
| Vật lý | Điều khiển mômen PD cộng bù bias; MuJoCo tích phân `mj_step` với bước 2 ms và trọng lực. |
| ROS 2 và RViz | Action `FollowJointTrajectory`, xuất trạng thái đo `/joint_states`, hiển thị qua `robot_state_publisher`. |

Phần SR5 cung cấp cách tổ chức FK/Jacobian, gán hệ D–H, đối chiếu mô hình và ý tưởng IK một ẩn. Công thức ABB được suy lại theo hình học và dấu trục của ABB. Xem [chi tiết động học](kinematics/README_VI.md).

## Chạy nhanh

Thực hiện các lệnh dưới đây từ **gốc repository `weldcom`** sau khi chuẩn bị môi trường theo [README chung](../README.md#chuẩn-bị-môi-trường). Script dùng Python ở `.venv-ros-mujoco`; có thể đổi bằng `MUJOCO_PYTHON`.

```bash
# FK, Jacobian và các nghiệm IK của một pose mẫu; không cần ROS
.venv-ros-mujoco/bin/python abb_irb1520id/kinematics/model.py 10 30 -60 20 -70 15 --ik

# Tính lại đường MoveIt, chạy vật lý, kiểm chứng và tạo đồ thị/GIF
bash abb_irb1520id/kinematics/run.sh --replan

# Mở MuJoCo tương tác, chạy lặp đường V
bash abb_irb1520id/view.sh --rate 2

# ROS 2 action điều khiển MuJoCo, cùng quan sát trạng thái đo trong RViz
bash abb_irb1520id/run_ros.sh --view --rviz --rate 2 --keep-open
```

`--rate 2` đặt tốc độ chạy khoảng hai giây mô phỏng trên mỗi giây thực, tùy khả năng máy; bước tích phân vẫn là 2 ms. Đóng cửa sổ hoặc nhấn Ctrl+C để kết thúc.

Trong viewer độc lập: **Space** tạm dừng, **P** tác dụng lực 10 N lên mỏ theo world +X trong 0,5 s mô phỏng, **R** reset về đầu. Reset và lặp lại gán trạng thái đầu; chưa có đoạn chuyển động quay về. Viewer của ROS bridge không dùng các phím này. `--keep-open` giữ tư thế cuối sau khi action hoàn thành.

Xuất lại PDF cần `reportlab` và font DejaVu Sans, sau khi đã tạo kết quả và GIF:

```bash
.venv-ros-mujoco/bin/python -m pip install -r abb_irb1520id/kinematics/requirements-report.txt
.venv-ros-mujoco/bin/python abb_irb1520id/kinematics/export_report.py
```

`kinematics/run.sh` tự xuất PDF nếu Python mô phỏng có `reportlab`; có thể chỉ định Python xuất báo cáo qua `REPORT_PYTHON`.

## Kết quả kiểm chứng ngày 08/12/2026

Các số dưới đây lấy từ lần chạy lại với **MuJoCo 3.12.0**. Đây là sai số tính toán và mô phỏng của mô hình hiện tại.

| Phép kiểm tra | Kết quả |
|---|---:|
| Pose FK → IK có nghiệm hợp lệ, gồm ngẫu nhiên/biên/gần kỳ dị | 206/206 |
| Sai khác lớn nhất phần tử ma trận FK D–H với URDF | 8,882 × 10⁻¹⁶ |
| Sai khác vị trí FK độc lập với MuJoCo | 9,176 × 10⁻¹⁶ m |
| Sai khác Jacobian với sai phân trung tâm | 4,441 × 10⁻¹⁰ |
| Pose đường V đối chiếu bằng IK bán giải tích, IK số và KDL | 2.571 |
| Sai số FK vị trí lớn nhất của nghiệm IK bán giải tích | 2,711 × 10⁻¹² mm |
| Sai số FK vị trí lớn nhất của nghiệm KDL | 0,009701 mm |
| Chênh góc lớn nhất giữa IK bán giải tích và KDL | 0,000783° |
| Mẫu nội suy MoveIt có va chạm / vượt giới hạn | 0 / 0 trên 15.420 mẫu |
| Sai số bám TCP lớn nhất / RMS trong vật lý | 0,014983 / 0,001252 mm |
| Bước vật lý có tiếp xúc robot / vượt giới hạn / bão hòa mômen | 0 / 0 / 0 |

Xem [kiểm chứng FK/IK](reference_results/kinematics/validation.json), [kiểm tra MoveIt](reference_results/kinematics/planning_summary.json) và [bám đường vật lý](reference_results/kinematics/tracking_summary.json). Kết quả ROS 2 action trước đó vẫn ở [reference_results/ros_execution_summary.json](reference_results/ros_execution_summary.json); lượt 08/12 kiểm tra lại MoveIt và MuJoCo độc lập; lượt 11/12 chạy lại sau khi đổi quy ước trục.

> **Quy ước góc khớp (11/12/2026):** URDF đã được đổi sang chiều dương của bộ điều khiển ABB: trục khớp lần lượt +Z, +Y, +Y, +X, +Y, +X (J2+ đổ ra trước, J3+ gập xuống, J4+ quay quanh +X, J5+ gập xuống). Nguồn cộng đồng dùng -Y/-X cho J2–J5. Giới hạn J5: ±135°, theo product spec ABB 3HAC090443 Rev. E và datasheet 2024 (17/12/2026: bỏ -90°..+135° lấy từ brochure cũ). `prepare.py` tự sửa lại URDF sau khi tải. Góc khớp trong `reference_results/` đã được tính lại theo quy ước mới; so với bản cũ, J2–J5 đổi dấu, chuyển động TCP không đổi. Các tệp ROS 2 (`ros_*.json`, `viewer_status.json`) và báo cáo PDF vẫn là bản cũ, theo quy ước trục cũ.

![Đối chiếu góc khớp KDL và IK bán giải tích](reference_results/kinematics/joint_angles.png)

![Đường TCP và sai số tính toán, bám đường](reference_results/kinematics/tcp_errors.png)

## Cấu trúc và dữ liệu

```text
abb_irb1520id/
├── assets/                       # URDF, 7 mesh STL, giấy phép
├── kinematics/                   # FK, D–H, Jacobian, hai bộ giải IK, kiểm chứng
├── output/pdf/                   # Báo cáo tiếng Việt 9 trang
├── reference_results/            # Kết quả tham khảo được lưu trong Git
│   └── kinematics/               # Lần chạy 08/12/2026: JSON, CSV, PNG, GIF
├── prepare.py, plan.cpp          # Tạo robot/phôi/pose đích; MoveIt/KDL
├── analyze.py, build_model.py    # Kiểm tra quỹ đạo và dựng MJCF
├── simulate.py, viewer_utils.py  # Điều khiển mômen và viewer MuJoCo
├── ros_trajectory.py             # Server/client FollowJointTrajectory
└── plan.sh, run.sh, view.sh, run_ros.sh
```

Sau khi chạy, `generated/` chứa URDF/SRDF, cấu hình, cảnh MJCF và pose đích; `results/` chứa quỹ đạo, trạng thái đo, log và kết quả mới. Hai thư mục này được Git bỏ qua. Bản kết quả tham khảo đã lưu trong `reference_results/` giúp xem ngay trên GitHub; chương trình vẫn tính vào `generated/` và `results/` khi chạy lại.

## Các phép thử riêng

```bash
# Chỉ lập lại quỹ đạo và dựng cảnh
bash abb_irb1520id/plan.sh

# Chạy toàn chu kỳ vật lý, không mở cửa sổ
bash abb_irb1520id/run.sh

# Thử lực đẩy mỏ và hồi phục
bash abb_irb1520id/run.sh --seconds 15 --disturbance

# Chạy action ROS 2, không mở cửa sổ
bash abb_irb1520id/run_ros.sh --rate 8

# Xuất ảnh MuJoCo
MUJOCO_GL=egl bash abb_irb1520id/run.sh --render
```

## Giao tiếp ROS 2

Luồng điều khiển: **pose TCP → MoveIt/KDL và kiểm tra va chạm → CSV khớp → ROS 2 action → điều khiển mômen → MuJoCo → `/joint_states` → RViz**.

Action server ở `/abb_arm_controller/follow_joint_trajectory`. Client gửi CSV đã tính; chưa cấu hình MoveGroup/RViz Execute gọi action trực tiếp. Domain mặc định **91** (ROKAE dùng **90**). Chỉ phát một nguồn `/joint_states` cho cùng robot/domain.

Chạy riêng trong các terminal đã đặt cùng môi trường:

```bash
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=91 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST

# Terminal 1
.venv-ros-mujoco/bin/python abb_irb1520id/ros_trajectory.py serve --view

# Terminal 2
.venv-ros-mujoco/bin/python abb_irb1520id/ros_trajectory.py send

# Terminal 3
ros2 launch "$PWD/abb_irb1520id/display.launch.py"
```

Goal phải có đủ `joint_1`…`joint_6`; điểm đầu tại t=0 phải khớp góc hiện tại trong 0,01 rad; stamp=0 chạy ngay. Hủy goal giữ góc đo được. Khởi động lại server để thực thi CSV từ đầu sau khi tới cuối. ROS dùng đồng hồ thời gian thực; `time_from_start` được thực thi theo thời gian mô phỏng; chưa phát `/clock`. Python bridge có thể đổi bằng `MUJOCO_ROS_PYTHON`.

## Giả thiết và phạm vi áp dụng

- Hình học lấy từ URDF cộng đồng, chưa xác nhận đầy đủ với CAD/hiệu chuẩn ABB. Giữ góc gá mặt bích **1,57 rad** và độ lệch cổ tay **0,676 mm** đúng mô hình nguồn. Mỏ flange–TCP **180 mm**, khối lượng **0,35 kg** là giả định.
- Khối lượng và quán tính được nhân đồng đều hệ số `170/468,421`, giữ COM nguồn. Cách này tạo mô hình số cho thử điều khiển; chưa khôi phục phân bố khối lượng ABB. Giới hạn mômen giả định là `[1000, 1000, 600, 200, 150, 100]` N·m, damping 0,2 và armature 0,01. Kết quả mômen chưa phù hợp để chọn động cơ hoặc đánh giá tải thật.
- IK bán giải tích dùng quét hữu hạn và Brent; có thể bỏ sót nghiệm tiếp xúc, nhánh hẹp hoặc họ nghiệm kỳ dị. Mọi nghiệm trả về được kiểm tra FK và giới hạn khớp. Hai bộ giải độc lập phục vụ đối chiếu toán học; quỹ đạo mô phỏng dùng nghiệm KDL đã kiểm tra mesh.
- Kiểm tra va chạm là lấy mẫu. MuJoCo dùng convex hull từng mesh nên khác phép kiểm tra mesh của MoveIt. Bỏ qua cặp khâu kề và cặp link_6–mỏ. Chưa có dây/ống, camera, đồ gá thật, backlash hoặc servo ABB.
- Phôi là tấm đặc với đường V trên bề mặt. TCP dùng tiến độ bậc ba, dừng ở góc V; lệnh góc nội suy tuyến tính và chưa bảo đảm gia tốc liên tục. Chưa có giới hạn gia tốc hãng, đoạn home–tiếp cận–rút mỏ, hồ quang, nhiệt hoặc nóng chảy.

## Nguồn và giấy phép

- [URDF/STL cộng đồng, revision đã khóa](https://github.com/work-r-labs/robots/tree/ab6aa489855256de07ba46c7b45887fdbc42b607/library/ABB/IRB1520ID_4_150_v1), kèm [giấy phép](assets/LICENSE) và [manifest/SHA256](reference_results/kinematics/sources.json).
- [CAD STEP chính hãng ABB](https://search.abb.com/library/Download.aspx?Action=Launch&DocumentID=9AKK106930A6517&DocumentPartId=&LanguageCode=en).
- [Datasheet IRB 1520ID](https://library.e.abb.com/public/8afae80b46614d93873b9867490e3a1a/IRB%201520ID%20datasheet_20240726.pdf).
- [Mô hình ROKAE SR5 trong repository](../rokae_sr5/README.md).

Giữ giấy phép nguồn cùng URDF/STL khi phân phối mô hình.
