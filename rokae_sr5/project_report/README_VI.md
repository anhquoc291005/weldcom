# Đồ án SR5: mô hình, động học và quỹ đạo với MuJoCo–ROS 2–MoveIt 2

Ngày đối chiếu: 17/11/2026. Tài liệu định hướng và giải thích thuật toán trên các tệp hiện có, kèm một kiểm tra FK/Jacobian mới. Không phải báo cáo tốt nghiệp hoàn chỉnh. Camera/point cloud giữ đúng phạm vi đã thống nhất: bên này lập chuyển động; bên khác xử lý dữ liệu camera.

Cập nhật: đã bổ sung [cách gán trục và bảng DH tiêu chuẩn được kiểm chứng](/home/anhquoc2910/Documents/ChatGPT/Weldcom/sr5_project_report/DH_STANDARD_VI.md), gồm hình x/z ở cấu hình zero và tư thế gập. Bảng biến đổi URDF bên dưới vẫn giữ quy ước ban đầu để đối chiếu.

## 1. Chuyển bố cục đồ án mẫu sang SR5

Repo tham chiếu người dùng đã gửi là [nhuthinh04/Parallel_robot_3RRR](https://github.com/nhuthinh04/Parallel_robot_3RRR). Dùng cách tổ chức các phần mô hình, động học, tĩnh học, động lực học và mô phỏng làm mẫu. SR5 là tay máy nối tiếp 6R; các phương trình vòng kín của robot song song 3RRR không chuyển nguyên sang SR5.

Tên đề tài gợi ý: **“Mô hình hóa, tính toán động học và lập quỹ đạo robot ROKAE SR5 ứng dụng hàn trên nền tảng ROS 2 và MuJoCo”.** Nếu đồ án tập trung camera, thay “ứng dụng hàn” bằng “đưa camera quan sát vùng hàn”.

| Phần báo cáo | Nội dung cụ thể cho SR5 | Sản phẩm cần trình bày |
|---|---|---|
| Tổng quan | Bài toán, đầu vào, đầu ra, phạm vi và tiêu chí đánh giá | Sơ đồ hệ thống, yêu cầu tốc độ/sai số |
| Mô hình robot | Đế, 6 khâu chuyển động, 6 khớp quay, flange/TCP/camera | Hình 3D, sơ đồ khâu–khớp, bảng biến đổi và giới hạn |
| Động học | FK, Jacobian, IK số KDL và lựa chọn nghiệm | Công thức, lưu đồ, ví dụ số và đối chiếu |
| Quỹ đạo | Đường TCP, hướng dụng cụ, nội suy, thời gian, liên tục và va chạm | q(t), q_dot(t), q_ddot(t), đường TCP và sai số |
| Tĩnh học/động lực học | Tải dụng cụ, trọng lực, lực ngoài, mômen, luật điều khiển nếu nằm trong yêu cầu | Phương trình chuyển động, đồ thị mômen và đáp ứng |
| Mô phỏng ROS 2–MuJoCo | Cấu trúc phần mềm, truyền quỹ đạo, phản hồi, các thử nghiệm | Hình mô phỏng, log, so sánh tham chiếu/thực |
| Kết luận | Điều đạt được, giả thiết, giới hạn và hướng phát triển | Bảng đánh giá theo mục tiêu ban đầu |

Để giữ nội dung học thuật, cần tự trình bày cách hình thành mô hình và thuật toán, sau đó dùng thư viện làm triển khai và kiểm chứng. Việc dùng MoveIt không thay thế phần giải thích IK trong báo cáo.

## 2. Hình robot và mô hình khâu–khớp

MuJoCo nhận các khâu cứng, khớp và mesh qua MJCF. Mesh từ hãng cung cấp hình dáng; `body`, `joint`, `inertial` và `actuator` xác định cơ cấu và vật lý. Cấu trúc này được mô tả trong [tài liệu mô hình MuJoCo](https://mujoco.readthedocs.io/en/stable/modeling.html#kinematic-tree).

Các hình sẵn dùng:

- [Robot render trực tiếp trong MuJoCo, tô màu theo khâu](/home/anhquoc2910/Documents/ChatGPT/Weldcom/sr5_project_report/results/sr5_mujoco_links.png). Mũi tên xanh là ký hiệu trục khớp, không phải bộ phận cơ khí; J1/J2 cùng gốc nên nhãn có thể che nhau.
- [Sơ đồ khâu–khớp có kích thước và trục quay](/home/anhquoc2910/Documents/ChatGPT/Weldcom/sr5_mujoco/results/sr5_link_joint_model.png).
- [Sơ đồ khâu–khớp dạng SVG](/home/anhquoc2910/Documents/ChatGPT/Weldcom/sr5_mujoco/results/sr5_link_joint_model.svg).
- [Hình mesh với kích thước ở tư thế gập](/home/anhquoc2910/Documents/ChatGPT/Weldcom/sr5_mujoco/results/sr5_kinematic_dimensions_bent.png). Hình này được vẽ từ mesh/biến đổi URDF bằng công cụ đồ thị, khác ảnh render native MuJoCo ở dòng đầu.

Chuỗi động học:

```text
L0 — J1 — L1 — J2 — L2 — J3 — L3 — J4 — L4 — J5 — L5 — J6 — L6 — Tool
```

L0 cố định; L1…L6 là khâu chuyển động. Mỗi Ji là một khớp quay có biến qi. J1 và J2 có cùng gốc theo URDF nhưng trục vuông góc, vẫn là hai khớp và có khâu L1 riêng.

### Bảng hình học lấy trực tiếp từ URDF

| Khớp | Khâu cha → khâu con | Tịnh tiến origin trong hệ cha, mm | Trục dương cục bộ | Biến đổi Ai(qi), đơn vị m |
|---|---|---|---|---|
| J1 | base → link1 | (0, 0, 328) | +Z | Trans(0,0,0.328) Rz(q1) |
| J2 | link1 → link2 | (0, 0, 0) | +Y | Ry(q2) |
| J3 | link2 → link3 | (50, 0, 400) | −Y | Trans(0.05,0,0.4) Ry(−q3) |
| J4 | link3 → link4 | (−50, 0, 400) | +Z | Trans(−0.05,0,0.4) Rz(q4) |
| J5 | link4 → link5 | (0, 136, 0) | −Y | Trans(0,0.136,0) Ry(−q5) |
| J6 | link5 → link6 | (0, 0, 103.5) | +Z | Trans(0,0,0.1035) Rz(q6) |

Nguồn: [xMateSR5 URDF trong checkout hãng](/home/anhquoc2910/Documents/ChatGPT/Weldcom/external/rokae_ros2/rokae_description/urdf/xMateSR5.urdf.xacro:53). Các góc origin rpy ở sáu khớp này bằng zero.

Đây là **bảng biến đổi theo URDF**, chưa phải bảng Denavit–Hartenberg. Nếu giảng viên yêu cầu DH/MDH, phải gán hệ trục theo quy ước đã chọn rồi suy ra bảng, sau đó đối chiếu FK với URDF. Các đoạn 400 mm đi kèm độ lệch 50 mm, nên khoảng cách giữa các gốc tương ứng là khoảng 403,113 mm.

Giới hạn khớp lấy từ mô hình đang dùng: q1/q4/q5/q6 ∈ [−6.2832, 6.2832] rad, q2 ∈ [−2.7925, 2.618] rad, q3 ∈ [−2.9671, 2.4435] rad. Phải đối chiếu lại biến thể robot trước khi áp dụng phần cứng.

## 3. Động học thuận và ví dụ số

Đặt q = [q1,…,q6]^T. Với base trùng world như demo:

\[
{}^0T_6(q)=A_1(q_1)A_2(q_2)A_3(q_3)A_4(q_4)A_5(q_5)A_6(q_6).
\]

\[
{}^0T_{TCP}(q)={}^0T_6(q)\,{}^6T_{TCP},\qquad
{}^0T_C(q)={}^0T_6(q)\,{}^6T_C.
\]

Trong demo, flange–TCP mỏ là Trans(0,0,0.18), flange–optical camera là Trans(0,0,0.12), tính bằng m. Đây là hai gá giả định khác nhau.

Tư thế minh họa:

\[
q=[0,30,-60,0,-90,0]^\circ.
\]

Kết quả tính mới bằng tích ma trận độc lập, làm tròn:

\[
{}^0T_6\approx
\begin{bmatrix}
-1&0&0&0.643301270\\
0&1&0&0.136000000\\
0&0&-1&0.595910162\\
0&0&0&1
\end{bmatrix}.
\]

Các tọa độ vị trí trong ma trận dùng m. Ở q = 0, gốc flange là (0, 0.136, 1.2315) m theo chuỗi URDF. Tư thế này không phải bán kính với 919 mm; chiều cao tuyệt đối của cấu hình không đồng nhất với thông số tầm với hãng.

## 4. Jacobian

Với khớp quay i, gọi ai là trục đơn vị và oi là gốc khớp, đều biểu diễn trong base; p là điểm cần tính vận tốc:

\[
J_i(q)=\begin{bmatrix}a_i\times(p-o_i)\\a_i\end{bmatrix},\qquad
\begin{bmatrix}v\\\omega\end{bmatrix}=J(q)\dot q.
\]

Ba hàng đầu là vận tốc tuyến tính; ba hàng sau là vận tốc góc, không phải đạo hàm Euler roll–pitch–yaw. Jacobian flange và TCP khác nhau nếu điểm tham chiếu khác nhau.

Ở tư thế mẫu trên, Jacobian tại flange, hàng theo [vx,vy,vz,wx,wy,wz], xấp xỉ:

```text
[ -0.136000   0.267910   0.053500   0.000000   0.103500   0.000000 ]
[  0.643301   0.000000   0.000000   0.103500   0.000000   0.000000 ]
[  0.000000  -0.643301   0.400000   0.136000   0.000000   0.000000 ]
[  0.000000   0.000000   0.000000   1.000000   0.000000   0.000000 ]
[  0.000000   1.000000  -1.000000   0.000000  -1.000000   0.000000 ]
[  1.000000   0.000000   0.000000   0.000000   0.000000  -1.000000 ]
```

Kiểm tra mới ngày 17/11: FK và Jacobian tính bằng tích biến đổi/trục khớp độc lập khớp với `mj_forward` và `mj_jacBody` của MuJoCo đến sai khác khoảng 1,3e-16 ở tư thế mẫu. Đây là kiểm tra nhất quán toán/mô hình.

## 5. MoveIt 2 thực sự dùng thuật toán IK nào?

Máy đang cài `moveit_kinematics` **2.12.4**. Cấu hình demo chọn:

```yaml
kinematics_solver: kdl_kinematics_plugin/KDLKinematicsPlugin
```

Nơi cấu hình: [prepare_robot.py](/home/anhquoc2910/Documents/ChatGPT/Weldcom/sr5_v_welding_demo/prepare_robot.py:45).

Tên thuật toán nên viết trong đồ án: **IK số kiểu Newton, sử dụng nghịch đảo giả Jacobian qua SVD, có điều chỉnh bước và xử lý giới hạn khớp, với cơ chế thử lại seed của KDL plugin trong MoveIt 2**.

### Mô hình toán của một lần lặp

Cho pose đích Td = (Rd,pd), từ nghiệm đang thử q(k) tính pose hiện tại T(q(k)) = (R,p). Sai số gồm cả vị trí và hướng:

\[
e(q)=\begin{bmatrix}p_d-p(q)\\
\operatorname{Log}(R_dR(q)^T)^\vee\end{bmatrix}.
\]

Vector quay trên biểu diễn trong base, cùng hệ với Jacobian. Nó không phải phép trừ trực tiếp hai bộ góc Euler.

Tuyến tính hóa lân cận cấu hình hiện tại:

\[
J(q_k)\Delta q_k\approx e(q_k).
\]

Trong trường hợp trọng số bằng 1:

\[
J=U\Sigma V^T,\qquad J^\dagger=V\Sigma^\dagger U^T,\qquad
\Delta q_k=J^\dagger e_k.
\]

Các singular value đủ lớn được nghịch đảo; các hướng dưới ngưỡng hạng số được bỏ trong phép giải. SVD cũng là công cụ đánh giá điều kiện/kỳ dị; không bảo đảm mọi pose đều có nghiệm.

Công thức có trọng số trong header cài trên máy là:

\[
\Delta q=W_q(W_xJW_q)^\dagger W_xe.
\]

Nguồn cục bộ: [chainiksolver_vel_mimic_svd.hpp](/opt/ros/jazzy/include/moveit_kinematics/moveit/kdl_kinematics_plugin/chainiksolver_vel_mimic_svd.hpp:74). Phần thực thi gọi phân rã và giải bằng Eigen JacobiSVD tại [mã MoveIt 2.12.4](https://github.com/moveit/moveit2/blob/2.12.4/moveit_kinematics/kdl_kinematics_plugin/src/chainiksolver_vel_mimic_svd.cpp#L100-L128).

Plugin tính FK/sai số, giải bước khớp, giảm bước khi sai số không giảm và chặn bước theo giới hạn. Nghiệm được kiểm tra qua callback; thất bại có thể dẫn tới seed ngẫu nhiên khác. Mặc định tối đa 500 vòng cho mỗi lần giải cục bộ và epsilon 1e-5, với cấu hình full-pose. Tham khảo [vòng lặp KDL](https://github.com/moveit/moveit2/blob/2.12.4/moveit_kinematics/kdl_kinematics_plugin/src/kdl_kinematics_plugin.cpp#L418-L521) và [tham số cài trên máy](/opt/ros/jazzy/include/moveit_kinematics/kdl_kinematics_parameters.hpp:74).

**Delta q trong vòng lặp IK là bước hiệu chỉnh góc, chưa phải vận tốc vật lý.** Tên biến `qdot_out` trong bộ giải vi phân không tự biến nó thành q_dot(t) khi hàm đang nhận sai số pose làm đầu vào.

DLS với dạng J^T(JJ^T + lambda²I)^(-1)e là bộ giải đã dùng riêng cho demo camera. Không ghi DLS hoặc Levenberg–Marquardt là thuật toán của KDL phiên bản này khi giải thích demo hàn.

### Những thao tác do chương trình bài toán thực hiện

- Lấy pose mục tiêu từ tệp đường TCP.
- Giữ nghiệm trước trong `RobotState`, làm seed cho điểm tiếp theo.
- Truyền callback kiểm tra giới hạn và va chạm vào `setFromIK`.
- Loại chuỗi nếu bước khớp giữa hai mẫu lớn hơn 0,05 rad.
- Kiểm tra FK, hướng, Jacobian, kỳ dị và các điểm nội suy.

Nguồn trực tiếp: [vòng giải IK của bài V](/home/anhquoc2910/Documents/ChatGPT/Weldcom/sr5_v_welding_demo/kinematics.cpp:67). Callback kiểm tra nghiệm không đồng nghĩa KDL tự tối ưu đường tránh chướng ngại.

## 6. Từ IK tại một điểm tới quỹ đạo sáu khớp

Một nghiệm IK chỉ cho một cấu hình q. Quỹ đạo phải cho biết robot đi qua những cấu hình nào, theo thứ tự nào và tại thời điểm nào.

### Cách đã dùng trong demo chữ V

1. Xác định đường TCP A–B–C và hướng mỏ hàn cố định.
2. Đặt luật thời gian cho mỗi nhánh bằng tiến độ bậc năm.
3. Lấy mẫu pose TCP tại các thời điểm ti.
4. Giải IK từng pose; dùng nghiệm trước làm seed và kiểm tra nhánh nghiệm.
5. Kiểm tra các đoạn nối, sai số bám đường, giới hạn, va chạm và kỳ dị.
6. Lưu (ti,qi), tính đạo hàm phục vụ phân tích; đưa tham chiếu sang bộ điều khiển mô phỏng.

Với một nhánh từ pA đến pB:

\[
u=t/T,\quad s(u)=10u^3-15u^4+6u^5,\quad p_d(t)=p_A+s(u)(p_B-p_A).
\]

\[
\dot p_d=\frac{30u^2-60u^3+30u^4}{T}(p_B-p_A),\qquad
\ddot p_d=\frac{60u-180u^2+120u^3}{T^2}(p_B-p_A).
\]

Tốc độ đỉnh là 1.875·L/T, vì vậy demo chọn T = 1.875·L/0.005 để tốc độ đỉnh đạt 5 mm/s. Tốc độ tăng rồi giảm; không phải tốc độ hàn không đổi suốt nhánh. Hai nhánh dừng ở B và giữ 0,6 s. Nếu yêu cầu hàn tốc độ đều, cần thiết kế đoạn tăng tốc/giảm tốc và xử lý góc đổi hướng phù hợp.

Tư thế orientation trong bài V giữ nguyên; với bài có hướng thay đổi, có thể nội suy quaternion bằng SLERP rồi kiểm tra hướng TCP theo yêu cầu công nghệ.

### Ví dụ số từ kết quả đã chạy

TCP mục tiêu: A = (0.43,0.055,0.305), B = (0.50,−0.055,0.305), C = (0.57,0.055,0.305) m. R = diag(1,−1,−1); TCP cách flange 0,18 m. Ba điểm này là vị trí TCP, cao hơn mặt phôi danh định 5 mm.

| Điểm | t (s) | q1 (°) | q2 (°) | q3 (°) | q4 (°) | q5 (°) | q6 (°) |
|---|---:|---:|---:|---:|---:|---:|---:|
| A | 0.000 | 169.005 | −11.968 | 91.407 | −180.000 | −76.625 | 169.005 |
| B, lúc tới | 48.894 | 158.037 | −21.854 | 79.740 | −180.000 | −78.407 | 158.037 |
| C | 98.388 | 171.773 | −31.660 | 66.492 | −180.000 | −81.848 | 171.773 |

Các nghiệm lấy từ log KDL trước đó, được kiểm tra FK lại trong lượt này; bảng đã làm tròn để đọc. Toàn quỹ đạo có 1.969 mẫu, không chỉ ba cấu hình trong bảng. Không cần và không nên đặt luật góc của từng khớp bằng nội suy A–B–C thưa nếu muốn bảo đảm TCP bám hai đoạn thẳng.

Kết quả trước đó: sai số FK lớn nhất khoảng 0,00995 mm, không phát hiện va chạm/vượt giới hạn ở 11.808 mẫu kiểm tra. Đây là số liệu mô phỏng, chưa phải độ chính xác thực tế.

### q_dot và q_ddot đến từ đâu?

Về quan hệ vi phân:

\[
\dot x=J\dot q,\qquad \ddot x=J\ddot q+\dot J\dot q.
\]

Trong phân tích dữ liệu hiện có, vận tốc và gia tốc được ước lượng bằng sai phân theo thời gian; gia tốc đó dùng cho đánh giá mẫu, chưa phải xác nhận quỹ đạo điều khiển liên tục. Phát lại hiện có nội suy tuyến tính giữa mẫu q; điều này không đảm bảo q_dot/q_ddot liên tục tại mọi mốc, dù đường Cartesian ban đầu có tiến độ bậc năm.

Một hướng hoàn thiện là tạo đường q(s) mượt và chọn s(t), khi đó:

\[
\dot q=q'(s)\dot s,\qquad
\ddot q=q''(s)\dot s^2+q'(s)\ddot s.
\]

Phải kiểm tra lại TCP và va chạm sau mọi bước làm mượt/nội suy.

### Các thuật toán MoveIt khác nằm ở đâu?

| Thành phần | Vai trò | Có trong demo hàn hiện tại? |
|---|---|---|
| KDL IK | Pose → cấu hình khớp | Có |
| Lấy mẫu đường Cartesian và IK nối tiếp | Chuyển đường TCP thành chuỗi q | Có, chương trình tự làm |
| `computeCartesianPath` | API tính đường Cartesian qua các waypoint | Không được gọi trong demo này |
| OMPL, ví dụ RRTConnect | Tìm đường nối cấu hình trong môi trường có chướng ngại | Chưa gọi trong demo; có thể dùng cho tiếp cận/rút |
| TOTG | Gán thời gian, vận tốc/gia tốc cho đường khớp | Chưa gọi; demo tự đặt thời gian Cartesian |
| Ruckig | Làm mượt có xét giới hạn jerk | Chưa gọi |

TOTG có thể thay đổi đường trong dung sai; cần kiểm tra lại đường hàn sau xử lý. Ruckig là bước riêng khi cần xét jerk. Nguồn: [MoveIt time parameterization](https://moveit.picknik.ai/main/doc/examples/time_parameterization/time_parameterization_tutorial.html). Không được khẳng định mọi lệnh MoveIt đều tự động gọi toàn bộ các thuật toán này.

## 7. Kết nối ROS 2 và MuJoCo trong đồ án

Kiến trúc triển khai đầy đủ dự kiến:

```text
CAD/đường hàn → pose TCP → MoveIt IK/planning → quỹ đạo có thời gian
                                               ↓
                               FollowJointTrajectory/controller
                                               ↓
                                  giao tiếp MuJoCo mô phỏng
                                               ↓
                                điều khiển mômen → mj_step
                                               ↓
                           joint_states/TF/clock → MoveIt + RViz
```

ROS 2 cung cấp truyền thông, thời gian và các thành phần điều khiển; MoveIt xử lý bài toán chuyển động; MuJoCo thực hiện mô phỏng cơ học. `joint_trajectory_controller` nhận các điểm có thời gian và nội suy để thực thi; cách sinh lệnh phụ thuộc command interface. Xem [tài liệu ROS 2 Control Jazzy](https://control.ros.org/jazzy/doc/ros2_controllers/joint_trajectory_controller/doc/userdoc.html).

Hiện tại pipeline hàn là **MoveIt/KDL → CSV → MuJoCo**, chưa có `FollowJointTrajectory` bridge live. Không ghi trong báo cáo rằng MoveIt đang trực tiếp điều khiển MuJoCo qua ROS trước khi triển khai và kiểm tra cầu nối.

Trong MuJoCo hiện có:

\[
\tau=K_p(q_{ref}-q)+K_d(\dot q_{ref}-\dot q)+h(q,\dot q).
\]

MuJoCo giải chuyển động từ mômen qua `mj_step`; h lấy từ `qfrc_bias`. Đây là PD+bù bias mô hình. Tên solver `Newton` trong MJCF là solver vật lý/ràng buộc, khác thuật toán lặp IK nói trên.

Chưa kiểm chứng inertial hãng, tải dụng cụ và mô hình servo thật; mômen và sai số mô phỏng phải trình bày cùng giả thiết. Nếu đưa tĩnh học vào báo cáo, định nghĩa rõ chiều wrench: với wrench ngoài tác dụng lên robot và bỏ ma sát, cân bằng là tau = g(q) − J^T F_external.

## 8. Bộ kết quả nên có để bảo vệ đồ án

1. Hình robot 3D và sơ đồ 6 khâu–6 khớp, quy ước hệ tọa độ, đơn vị và dấu góc.
2. Bảng thông số có nguồn, các ma trận Ai và phép nhân FK; đối chiếu ít nhất một tập cấu hình.
3. Jacobian hình học và sai phân kiểm chứng; thảo luận kỳ dị theo singular value có chuẩn hóa đơn vị.
4. Lưu đồ IK, công thức SVD, seed, dung sai, giới hạn, tiêu chí thất bại và xử lý nhánh nghiệm.
5. Đồ thị sáu góc, sáu vận tốc và sáu gia tốc; đường TCP mục tiêu/thực; sai số vị trí/hướng.
6. Thống kê va chạm, khoảng cách tới giới hạn và tỷ lệ hoàn thành đường.
7. Nếu có điều khiển động lực học: mômen, đáp ứng khi có tải/nhiễu, sai số bám và giới hạn mô hình.
8. Tách số liệu đã đo khỏi phần kiến trúc còn dự kiến; nêu camera giả định và phần point cloud do bên khác làm.

## 9. Tệp và cách tái tạo

- [Kết quả FK/Jacobian và ví dụ IK chính xác](/home/anhquoc2910/Documents/ChatGPT/Weldcom/sr5_project_report/results/numerical_examples.json).
- [Ba cấu hình A–B–C dạng CSV](/home/anhquoc2910/Documents/ChatGPT/Weldcom/sr5_project_report/results/V_path_ABC.csv).
- [Đồ thị động học bài V hiện có](/home/anhquoc2910/Documents/ChatGPT/Weldcom/sr5_v_welding_demo/results/kinematics.png).
- [Mô hình MuJoCo robot riêng](/home/anhquoc2910/Documents/ChatGPT/Weldcom/sr5_mujoco/generated/sr5_robot_only.xml).

Tái tạo ví dụ số và ảnh native MuJoCo (không chạy lại IK):

```bash
cd /home/anhquoc2910/Documents/ChatGPT/Weldcom
MUJOCO_GL=egl /home/anhquoc2910/miniforge3/bin/python3 sr5_project_report/build_examples.py
```

Mở robot riêng để quan sát các khớp:

```bash
cd /home/anhquoc2910/Documents/ChatGPT/Weldcom
/home/anhquoc2910/miniforge3/bin/python3 sr5_mujoco/robot_only.py
```

Trong viewer: 1–6 chọn khớp, +/− thay mục tiêu 5°, Space tạm dừng, R trở về pose gập qua điều khiển. Muốn xem bài hàn có vật lý, dùng `sr5_mujoco/view.sh` theo README của thư mục đó.

Tệp C++ tính IK/FK/Jacobian: [kinematics.cpp](/home/anhquoc2910/Documents/ChatGPT/Weldcom/sr5_v_welding_demo/kinematics.cpp). Tệp tạo đường chữ V: [prepare_workpiece.py](/home/anhquoc2910/Documents/ChatGPT/Weldcom/sr5_v_welding_demo/prepare_workpiece.py). Tệp điều khiển vật lý: [simulate.py](/home/anhquoc2910/Documents/ChatGPT/Weldcom/sr5_mujoco/simulate.py).
