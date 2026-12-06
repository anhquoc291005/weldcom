# ABB IRB 1520ID — MuJoCo và ROS 2

Bản mô phỏng riêng cho ABB IRB 1520ID-4/1.5, xây dựng trong thư mục `weldcom` ngày 06/12/2026. Giữ nguyên các demo ROKAE SR5.

## Chạy nhanh

Từ thư mục gốc `weldcom`:

```bash
# MuJoCo độc lập, chạy lặp lại đường hàn chữ V
bash abb_irb1520id/view.sh --rate 2

# ROS 2 điều khiển MuJoCo; đồng thời xem robot trong RViz
bash abb_irb1520id/run_ros.sh --view --rviz --rate 2 --keep-open
```

`--rate 2` chạy khoảng hai giây mô phỏng trong mỗi giây thực, tùy khả năng máy; bước vật lý vẫn là 2 ms. Đóng cửa sổ MuJoCo hoặc nhấn Ctrl+C ở terminal để kết thúc. Với `--keep-open`, sau khi hoàn thành quỹ đạo, ROS giữ tư thế cuối để quan sát. Không tự đưa robot về điểm đầu.

Trong viewer độc lập: Space tạm dừng; P đẩy mỏ 10 N theo world +X trong 0,5 giây mô phỏng; R reset về đầu. Các phím này không áp dụng cho viewer của ROS bridge. Reset và vòng lặp của viewer độc lập gán lại trạng thái ban đầu; không phải quỹ đạo quay về.

## Đã thực hiện

- Dùng URDF và bảy mesh STL công khai của work-r-labs/robots, khóa phiên bản trong `generated/sources.json`; giấy phép đi kèm trong `assets/LICENSE`.
- Thêm mỏ thẳng giả định, khoảng flange–TCP 180 mm, khối lượng 0,35 kg; phôi tấm, bàn, đường V và khối vàng 100 g kiểm tra trọng lực/tiếp xúc.
- MoveIt 2/KDL giải IK cho 2.571 điểm trên đường V, giữ trục mỏ hướng xuống. Kiểm tra giới hạn khớp, tự va chạm, va chạm với bàn/phôi, bước nhảy nghiệm, kỳ dị và FK/Jacobian.
- Kiểm tra thêm 15.420 mẫu nội suy khớp giữa các waypoint. Đây là kiểm tra lấy mẫu, không phải chứng minh liên tục hoặc bảo đảm khoảng hở an toàn trên robot thật.
- MuJoCo thực hiện tích phân `mj_step`, điều khiển mômen PD cộng bù bias; không phát lại góc bằng cách gán qpos từng frame.
- ROS 2 nhận `FollowJointTrajectory` tại `/abb_arm_controller/follow_joint_trajectory`, phát góc/vận tốc đo được trên `/joint_states`; RViz dùng các giá trị đo này qua robot_state_publisher.

Luồng chạy: **đường TCP → MoveIt/KDL và kiểm tra va chạm → CSV quỹ đạo khớp → ROS 2 action → bộ điều khiển mômen → MuJoCo → /joint_states → RViz**.

Client hiện gửi CSV đã tính bằng MoveIt. Chưa cấu hình MoveGroup/RViz Execute gọi action trực tiếp; không có bộ điều khiển robot ABB thật.

## Lệnh tính lại và kiểm tra

```bash
# Tải tài nguyên nếu thiếu, tính lại IK, kiểm tra và dựng MJCF
bash abb_irb1520id/plan.sh

# Chạy toàn chu kỳ vật lý, không mở cửa sổ
bash abb_irb1520id/run.sh

# Kiểm tra đẩy mỏ rồi hồi phục
bash abb_irb1520id/run.sh --seconds 15 --disturbance

# Kiểm tra gửi action ROS 2, không mở cửa sổ
bash abb_irb1520id/run_ros.sh --rate 8

# Ảnh từ bộ render MuJoCo
MUJOCO_GL=egl bash abb_irb1520id/run.sh --render
```

Các script dùng ROS 2 Jazzy và Python từ `../.venv-ros-mujoco`. CMake dùng `/usr/bin/python3`. Có thể đổi Python MuJoCo qua `MUJOCO_PYTHON`, hoặc Python bridge qua `MUJOCO_ROS_PYTHON`. Máy mới cần chuẩn bị các phụ thuộc theo README tại gốc repository. Lần tải đầu cần mạng; những lần tiếp theo dùng tài nguyên cục bộ.

ROS domain mặc định là **91**, khác demo SR5 domain 90. Khi dùng terminal riêng:

```bash
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=91 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST

# Terminal 1: máy chủ vật lý
.venv-ros-mujoco/bin/python abb_irb1520id/ros_trajectory.py serve --view

# Terminal 2: gửi quỹ đạo một lần
.venv-ros-mujoco/bin/python abb_irb1520id/ros_trajectory.py send

# Terminal 3, nếu cần: xem trạng thái đo bằng RViz
ros2 launch "$PWD/abb_irb1520id/display.launch.py"
```

Goal phải có đủ `joint_1` đến `joint_6`; điểm đầu tại t=0 phải khớp cấu hình hiện tại trong 0,01 rad; stamp=0 chạy ngay. Muốn chạy lại CSV từ đầu sau khi đã tới cuối, khởi động lại server. Hủy goal sẽ giữ góc đo được. Đồng hồ ROS dùng thời gian thực, còn `time_from_start` được thực thi theo thời gian mô phỏng; chưa cung cấp `/clock`.

## Kết quả và các tệp

| Tệp | Nội dung |
|---|---|
| `generated/sources.json` | Nguồn, phiên bản, SHA256 và giả thiết khối lượng/mômen |
| `generated/abb_torch.urdf`, `.srdf` | Robot và mỏ; nhóm `abb_arm` |
| `generated/abb_scene.xml` | Cảnh MuJoCo |
| `generated/scene.json`, `targets.csv` | Bố trí phôi và tư thế TCP đặt |
| `results/summary.json` | IK, FK, Jacobian, kiểm tra va chạm lấy mẫu |
| `results/trajectory_checks.json` | Giới hạn góc/vận tốc; gia tốc chỉ được thống kê |
| `results/tracking_summary.json`, `tracking.csv` | Kết quả bám đường bằng vật lý |
| `results/disturbance_summary.json`, `disturbance.csv` | Thử lực 10 N và hồi phục |
| `results/ros_execution_summary.json` | Kết quả thực thi action ROS 2 |
| `results/mujoco_scene.png` | Ảnh cảnh mô phỏng |

Chu kỳ đường V khoảng 128,406 giây mô phỏng. Quỹ đạo TCP có tăng/giảm tốc tại đầu và cuối mỗi nhánh, tốc độ danh nghĩa cực đại 5 mm/s. MuJoCo và MoveIt khớp FK ở mức khoảng 7e-16 m và Jacobian khoảng 1e-15 trong các mẫu kiểm tra; đây là kiểm chứng chuyển đổi mô hình, không phải độ chính xác của ABB thật. Các số đo chạy cụ thể nằm trong báo cáo JSON, không được coi là thông số hãng.

## Giới hạn mô hình cần giữ khi sử dụng

**Khối lượng, quán tính và giới hạn mômen là ước lượng cho mô phỏng.** URDF cộng đồng có tổng khối lượng khoảng 468,421 kg, không phù hợp thông số ABB 170 kg. Bản này nhân đồng đều khối lượng và tensor quán tính với hệ số 170/468,421; giữ COM nguồn. Cách này tạo mô hình số nhất quán để thử điều khiển, không khôi phục được phân bố khối lượng ABB. Motor được đặt giới hạn giả định `[1000,1000,600,200,150,100]` N.m. Damping 0,2 và armature 0,01 cũng là giả thiết. Không dùng kết quả mômen để chọn động cơ hay đánh giá tải robot thật.

Hình học và trục khớp lấy từ mô hình cộng đồng, chưa xác nhận toàn bộ với CAD/hiệu chuẩn của robot ABB thực. MoveIt kiểm tra mesh; MuJoCo dùng convex hull từng mesh nên hai phép kiểm tra có thể khác nhau. Chỉ bỏ qua các cặp khâu kề nhau, cùng cặp link_6–mỏ vì các frame flange/tool trung gian không có hình học. Chưa mô hình hóa camera, dây/ống hàn, đồ gá thực tế, backlash và servo hãng.

Phôi hiện tại là tấm đặc với đường V minh họa trên bề mặt, không phải mối ghép có rãnh thực. Đây là mô phỏng cơ học tay máy trong cảnh hàn: chưa có hồ quang, nhiệt, nóng chảy, biến dạng hoặc bồi đắp vật liệu. Bắt đầu ngay ở đầu đường hàn, chưa có đoạn home–tiếp cận–rút mỏ. Nội suy lệnh góc tuyến tính; chưa bảo đảm gia tốc liên tục tại các nút và chưa có giới hạn gia tốc chính hãng.

## Nguồn

- [URDF, STL, USD cộng đồng](https://github.com/work-r-labs/robots/tree/ab6aa489855256de07ba46c7b45887fdbc42b607/library/ABB/IRB1520ID_4_150_v1)
- [CAD STEP chính hãng ABB](https://search.abb.com/library/Download.aspx?Action=Launch&DocumentID=9AKK106930A6517&DocumentPartId=&LanguageCode=en)
- [Datasheet ABB IRB 1520ID](https://library.e.abb.com/public/8afae80b46614d93873b9867490e3a1a/IRB%201520ID%20datasheet_20240726.pdf)

Giữ giấy phép nguồn cùng các mesh khi chuyển mô phỏng sang máy khác.
