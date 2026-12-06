# ROS 2 và MuJoCo cho ROKAE SR5 trong repo weldcom

Từ thư mục gốc `weldcom`, chuẩn bị môi trường theo README gốc rồi chạy:

```bash
bash run_rokae.sh --view --rate 2
bash rokae_sr5/simulation/mujoco/run_ros.sh --view --rate 2
```

Bridge dùng môi trường `.venv-ros-mujoco` tại gốc repository. Các hướng dẫn lịch sử bên dưới mô tả mô hình và kiểm chứng; đường dẫn/môi trường cũ cần thay theo cấu trúc repo mới. Kết quả tham khảo nằm trong `rokae_sr5/reference_results/mujoco/`.

---

# SR5 trong MuJoCo: mô phỏng động lực học bám đường V

Đã dựng và kiểm tra trên máy này ngày 11/11/2026, dùng MuJoCo 3.12.0 hiện có trong Miniforge. Không cần ROS chạy đồng thời.

Mô hình MJCF dùng hình học khâu–khớp và tensor quán tính từ URDF SR5 chính thức đã tải ở `../external/rokae_ros2`. Quỹ đạo tham chiếu lấy từ bài MoveIt/KDL trong `../rokae_sr5/trajectory/v_path/results/trajectory.csv`. Phôi là tấm phẳng có đường chữ V được tạo cục bộ cho bài thử, không phải nhãn đường hàn của weldment-dataset.

## Điều khiển qua ROS 2

Từ thư mục Weldcom, chạy bài hàn chữ V với cửa sổ MuJoCo.

~~~bash
bash rokae_sr5/simulation/mujoco/run_ros.sh --view
~~~

Để tính lại quỹ đạo với MoveIt 2/KDL trước khi gửi, chạy `bash rokae_sr5/simulation/mujoco/run_ros.sh --replan --view`. Để kiểm tra nhanh trong terminal, chạy `bash rokae_sr5/simulation/mujoco/run_ros.sh --rate 4`. Hệ số tốc độ thay đổi tiến trình mô phỏng so với thời gian thật. Các mốc của đường hàn vẫn tính theo giây mô phỏng. Lệnh dùng ROS 2 Jazzy và `.venv-ros-mujoco` với Python 3.12, rclpy, NumPy, SciPy và MuJoCo.

Client chuyển `trajectory.csv` từ MoveIt 2/KDL thành `JointTrajectory` gồm `joint1` đến `joint6` và các mốc `time_from_start`. Server `/sr5_arm_controller/follow_joint_trajectory` nhận action `control_msgs/action/FollowJointTrajectory` rồi điều khiển mômen PD cộng bù bias ở mỗi bước MuJoCo 2 ms. Góc và vận tốc đo trong MuJoCo được phát trên `/joint_states`. Action trả phản hồi bám và kết quả hoàn thành, lỗi dung sai hoặc hủy lệnh. Báo cáo cuối lượt có số bước vật lý, sai số bám khớp, sai số bám TCP lấy mẫu mỗi 20 ms và số bước có tiếp xúc robot. Sai số TCP được đo so với FK của quỹ đạo khớp đặt.

Server khởi tạo một lần ở vị trí đầu bài V. Với một goal mới có điểm đầu tại t = 0, điểm đó phải khớp với cấu hình hiện tại trong 0,01 rad. Server nhận đủ sáu khớp, dùng header stamp bằng 0 để chạy ngay, nội suy tuyến tính góc nếu chỉ có vị trí và dùng spline nếu có vận tốc/gia tốc. Nếu dùng RViz cùng lúc, tắt node phát lại CSV cũ để tránh hai nguồn `/joint_states`.

Có thể chạy server và gửi lệnh từ hai terminal riêng. Trong cả hai terminal, thiết lập cùng ROS domain từ thư mục Weldcom.

~~~bash
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=90 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST

# Terminal 1
.venv-ros-mujoco/bin/python rokae_sr5/simulation/mujoco/ros_trajectory.py serve --view

# Terminal 2
.venv-ros-mujoco/bin/python rokae_sr5/simulation/mujoco/ros_trajectory.py send
~~~

Luồng đã nối là MoveIt 2/KDL → client ROS 2 → action → MuJoCo. Client hiện gửi dữ liệu do chương trình IK xuất ra. Giao diện Execute của MoveGroup sẽ cần cấu hình riêng nếu muốn gọi cùng action qua RViz.

## Chạy mô phỏng độc lập

```bash
cd /home/anhquoc2910/Documents/ChatGPT/Weldcom/sr5_mujoco
bash view.sh
```

- **Space:** tạm dừng/tiếp tục.
- **P:** tác dụng lực 10 N theo world +X lên thân mỏ trong 0,5 giây mô phỏng; quan sát robot lệch rồi trở lại đường.
- **R:** reset robot về cấu hình đầu, đồng thời thả lại khối lập phương.
- Đóng cửa sổ để dừng. Chu trình tự reset sau khi hoàn thành đường V và giữ cuối đường thêm khoảng 3 giây. Đoạn reset không phải chuyển động vật lý về điểm đầu.
- Muốn xem nhanh: `bash view.sh --rate 4`. Timestep vẫn 2 ms; tăng số bước vật lý cho mỗi frame. Tốc độ thực tế còn phụ thuộc máy.

Mỏ màu đồng, đường V màu đỏ, chấm TCP màu xanh, khối lập phương màu vàng là vật thử trọng lực/tiếp xúc. Phôi và bàn được cố định trong world; khối vàng có sáu bậc tự do và rơi xuống mặt phôi.

Chạy kiểm tra không mở cửa sổ:

```bash
bash run.sh
```

Lệnh build lại MJCF, chạy hết đường V khoảng 98,4 giây mô phỏng và giữ thêm 1 giây để đo. Kết quả trả về mã 0 và `results/tracking_summary.json` có `passed: true` khi các kiểm tra định nghĩa trong chương trình đạt.

Thử lực nhiễu và tạo ảnh:

```bash
bash run.sh --seconds 15 --disturbance
MUJOCO_GL=egl bash run.sh --render
```

Hai lệnh kiểm tra ghi vào báo cáo riêng `tracking_summary.json` và `disturbance_summary.json`. CSV là log số tại mỗi 20 ms, không phải lệnh servo cho robot thật. Có thể đổi Python bằng biến `MUJOCO_PYTHON`; mặc định `/home/anhquoc2910/miniforge3/bin/python3` vì môi trường đó đã có MuJoCo và NumPy.

## Điều gì đang được tính?

1. MoveIt/KDL đã tính góc khớp tham chiếu `q_ref(t)` cho TCP bám chữ V. MuJoCo tái sử dụng dữ liệu này; chưa giải IK mới trong mỗi bước vật lý.
2. Khi bắt đầu/reset, đặt robot ở cấu hình đầu và vận tốc zero.
3. Sau đó mỗi bước, bộ điều khiển đọc góc/vận tốc hiện tại để tính mômen:

\[
\tau=K_p(q_{ref}-q)+K_d(\dot q_{ref}-\dot q)+h(q,\dot q).
\]

`h` lấy từ `data.qfrc_bias`, chứa thành phần trọng lực và Coriolis/ly tâm của mô hình. Đây là **PD cộng bù bias**, không có thành phần feedforward gia tốc `M(q)*qddot_ref`.

4. Mômen được giới hạn theo các giá trị `effort` của URDF đang dùng: `[113, 113, 70, 25, 25, 19]` N.m.
5. MuJoCo thực hiện `mj_step` để giải động lực học, các ràng buộc tiếp xúc/giới hạn khớp và tích phân trạng thái. Timestep 0,002 giây; integrator `implicitfast`, solver `Newton`, gravity `[0,0,-9.81]` m/s².

\[
M(q)\ddot q+h(q,\dot q)
=\tau+J_c^Tf_c+\tau_{passive}+\tau_{external}.
\]

Góc thực tế được sinh từ phương trình chuyển động, **không gán trực tiếp từ CSV ở từng frame**. Vì vậy khi bị lực đẩy, mỏ có thể lệch khỏi đường rồi được bộ điều khiển kéo về. Khi tắt mômen, tay máy chuyển động do trọng lực.

## Kiểm tra đã thực hiện

- So sánh FK và Jacobian MuJoCo với MoveIt ở các mẫu cách nhau 20 dòng, khoảng 99 cấu hình: sai khác lần lượt khoảng `6e-16 m` và `1e-15`. Đây là kiểm tra chuyển đổi hình học, không xác nhận độ chính xác robot thật.
- Chạy vật lý hết đường V, ghi sai số TCP, sai số khớp, mômen, vi phạm giới hạn và contacts của robot ở mỗi bước 2 ms.
- Khối lập phương 100 g rơi và nằm trên phôi: tâm dừng gần z = 0,310 m, có lực tiếp xúc khác zero.
- Tắt toàn bộ sáu mômen trong một lần thử riêng 0,2 giây: các khớp thay đổi do trọng lực, chứng tỏ mô hình không bị khóa hoặc phát lại qpos.
- Thử lực ngang 10 N lên thân mỏ trong khoảng 10–10,5 giây: quan sát độ lệch và hồi phục sau khi bỏ lực.

Báo cáo chính xác nằm trong `results/`. Giá trị cực đại rất nhỏ của bài bám đường thường là nhờ bù bias bằng đúng mô hình đang mô phỏng và tốc độ thấp. Không dùng sai số này để suy ra độ chính xác của SR5 thật.

## Các giả thiết cần biết trước khi làm thí nghiệm vật lý sâu hơn

- **Quán tính:** giữ mass, COM, tensor từ URDF. Đã kiểm tra xác định dương và bất đẳng thức các mômen quán tính chính; chưa xác minh chúng với phần cứng SR5-5/0.9C cụ thể. Không dùng mômen mô phỏng làm kết luận chọn động cơ/payload thật.
- **Dụng cụ:** mỏ giả định 0,35 kg, dạng trụ dài 150 mm, bán kính 6 mm. Khoảng mặt bích–TCP là 180 mm; COM mỏ nằm ở −95 mm theo Z của TCP. Cần thay bằng dữ liệu mỏ thực.
- **Khớp:** damping 0,2 N.m.s/rad và armature 0,01 kg.m² là giả thiết ổn định số; chưa mô hình hóa hộp giảm tốc, ma sát khô, backlash, servo hãng, độ trễ hay encoder.
- **Điều khiển:** gain PD nằm ở đầu `simulate.py`, do bài thử chọn. Motor mômen lý tưởng, chưa có đường đặc tính tốc độ–mômen hoặc giới hạn nhiệt/điện.
- **Va chạm robot:** visual mesh được giữ; mỗi collision mesh dùng một convex hull, bỏ qua các cặp khâu kề nhau. Hình học tiếp xúc là xấp xỉ và có thể khác kết quả FCL trên mesh trước đó.
- **Va chạm phôi:** hình hộp đặc 260 × 220 × 8 mm; rãnh V nông chỉ hiển thị. Muốn mô phỏng mũi chạm rãnh phải phân rã hình học tiếp xúc phù hợp và khai báo mũi hàn.
- **Môi trường:** bàn/phôi cố định, tiếp xúc mềm với ma sát giả định. Muốn thử gá kẹp, trượt phôi hoặc lực tiếp xúc phải thêm bậc tự do và tham số tương ứng.
- **Quá trình hàn:** chưa có hồ quang, nhiệt, nóng chảy, bồi đắp kim loại hay biến dạng. Đây là mô phỏng vật lý cơ học của tay máy trong cảnh hàn.
- **Chu trình:** bắt đầu ở pose đầu đường; chưa có đoạn từ home, tiếp cận/rút mỏ. Chuỗi tham chiếu nội suy tuyến tính từ IK lấy mẫu, chưa phải bộ lập quỹ đạo servo hoàn chỉnh.

## Tệp chính

| Tệp | Vai trò |
|---|---|
| `build_model.py` | Chuyển cây URDF và inertial sang MJCF, thêm cảnh và motors |
| `generated/sr5_scene.xml` | Mô hình MuJoCo có thể chỉnh sửa |
| `generated/model_report.json` | Giả thiết và thông số mô hình |
| `simulate.py` | Vòng điều khiển, `mj_step`, kiểm tra và viewer |
| `results/tracking_summary.json` | Đánh giá một chu kỳ bám đường |
| `results/disturbance_summary.json` | Đánh giá thử lực đẩy 10 N |
| `results/mujoco_scene.png` | Ảnh render trực tiếp từ MuJoCo |

Nguồn tham khảo: [MuJoCo Modeling](https://mujoco.readthedocs.io/en/stable/modeling.html), [Computation](https://mujoco.readthedocs.io/en/stable/computation/index.html), [Python viewer](https://mujoco.readthedocs.io/en/stable/python.html), [ROKAE ROS 2](https://github.com/RokaeRobot/rokae_ros2). Giữ giấy phép nguồn/mesh trong checkout `external/` khi chia sẻ dự án.
