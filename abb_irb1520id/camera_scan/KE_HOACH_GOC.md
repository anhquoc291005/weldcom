# Kế hoạch giao Claude: quét camera theo bán cầu với ABB IRB 1520ID

Ngày lập: 11/12/2026. Ngôn ngữ báo cáo và hướng dẫn: tiếng Việt.

## 1. Nhiệm vụ và phạm vi

Bạn là Claude đang làm việc trực tiếp trên repository robot của tôi. Hãy triển khai chức năng lập kế hoạch, trực quan hóa và mô phỏng robot ABB mang camera chụp quanh phôi theo các vòng tròn trên bán cầu. Đọc repository trước khi sửa; thực hiện theo các giai đoạn dưới đây và kiểm chứng kết quả bằng các lệnh chạy được.

Tên robot người dùng có thể viết là “ABB IRD 1520D”; mô hình đã kiểm tra trong workspace là **ABB IRB 1520ID-4/1.5**, thư mục `abb_irb1520id/`. Xác nhận tên từ URDF và README ở repository thực tế, không tự chuyển sang robot khác.

Yêu cầu chính:

- Tâm bán cầu O nằm tại tâm **mặt trên bàn phôi**; trục bán cầu là pháp tuyến đi lên của mặt bàn.
- Bán kính ban đầu R = 328 mm, có thể cấu hình.
- Vị trí tâm quang học camera nằm trên các vòng tròn có tâm trên trục bán cầu.
- Các điểm trên mỗi vòng được chia đều, số lượng chẵn; vòng lớn có nhiều điểm hơn theo quy tắc bước cung.
- Camera hướng về O theo chế độ mặc định; hỗ trợ cấu hình một vùng đích khác trên phôi, có hiển thị sự khác biệt.
- Phân tích khả năng đạt tư thế, va chạm, gần kỳ dị, giới hạn khớp và độ phủ hình học.
- Lập đường đi thực sự giữa các điểm, mô phỏng dừng–chụp và xuất dữ liệu bàn giao cho bên xử lý ảnh.

**Sản phẩm cần hoàn thành là tính năng chạy được trong repo, không chỉ một báo cáo hoặc hình minh họa.**

Phạm vi phiên bản này là mô phỏng và xuất dữ liệu. Không kết nối/ra lệnh robot ABB thật, không tự tạo một chương trình RAPID rồi tuyên bố có thể chạy trực tiếp. Camera thật, thu ảnh thật, tái dựng point cloud và hiệu chuẩn phần cứng chưa được mặc định là có sẵn.

Giữ nguyên khả năng chạy demo hàn cũ và các demo SR5. Không ghi đè kết quả cũ bằng kết quả quét camera. Không xóa hoặc hoàn tác thay đổi có sẵn của người dùng.

## 2. Bối cảnh repository đã kiểm tra

Workspace hiện tại resolve thành `/home/anhquoc2910/Weldcom_2026`. Khi chuyển sang máy/repo khác, tự tìm repository root; không hard-code đường dẫn máy này vào mã mới.

| Tệp/thư mục có sẵn | Vai trò và điểm cần chú ý |
|---|---|
| `abb_irb1520id/README_VI.md` | Mô tả kiến trúc, cách chạy và các giả thiết hiện tại. |
| `abb_irb1520id/assets/IRB1520ID_4_150.urdf` | Mô hình robot cộng đồng; có mesh và giấy phép đi kèm. |
| `abb_irb1520id/prepare.py` | Chuẩn bị URDF/SRDF, bàn/phôi và đường V; đang thêm mỏ hàn, sinh lại nhiều file. |
| `abb_irb1520id/plan.cpp` | MoveIt/KDL, nhóm `abb_arm`, tip `welding_tcp`; kiểm tra FK, Jacobian, collision. |
| `abb_irb1520id/build_model.py`, `simulate.py` | Chuyển mô hình và mô phỏng MuJoCo với điều khiển mômen. |
| `abb_irb1520id/ros_trajectory.py` | Action FollowJointTrajectory và trạng thái khớp đo trong mô phỏng. |
| `abb_irb1520id/display.launch.py`, `scene_markers.py` | Hiển thị RViz và cảnh hiện có. |
| `abb_irb1520id/generated/scene.json`, `scene_params.yaml` | Bố trí bàn/phôi demo; là file sinh ra, không nên sửa tay làm nguồn cấu hình. |
| `sr5_camera_scan/` | Tham khảo pose camera, kiểm tra nhìn thấy, ổn định trước chụp và xuất dữ liệu; không sao chép động học/góc khớp SR5 sang ABB. |

Nền hiện tại: ROS 2 Jazzy, MoveIt 2/KDL, MuJoCo, môi trường Python `.venv-ros-mujoco`; ROS domain demo ABB là 91. Xác minh môi trường trước khi cài thêm dependency hoặc thay kiến trúc.

Các hạn chế đã quan sát, cần xử lý đúng:

1. Planner hàn giữ hướng mỏ, dùng tip `welding_tcp` và waypoint dày; chưa phải planner chụp camera thưa.
2. `plan.cpp` hiện chặn bước nhảy nghiệm > 0,05 rad giữa waypoint hàn. Không áp nguyên ngưỡng này cho hai điểm chụp xa nhau; cần phân biệt điểm chụp với mẫu nội suy chuyển động.
3. Jacobian hiện chuẩn hóa phần tuyến tính bằng chiều dài 1,5 m, kiểm tra sigma nhỏ nhất tại waypoint; phần nội suy dày chủ yếu kiểm tra collision/bounds và sai số Cartesian. Cần kiểm tra gần kỳ dị trên toàn đường quét mới.
4. Ngưỡng sigma `1e-4` hiện tại chỉ là tiêu chí số của bài thử cũ, không phải ngưỡng vận hành an toàn được ABB xác nhận.
5. Demo độc lập reset trạng thái khi lặp; chưa có đường về vật lý. Luồng quét mới không được dùng reset/teleport làm đường về hoặc đường đổi cấu hình.
6. Gia tốc hiện chưa được giới hạn đầy đủ; khối lượng, quán tính và giới hạn mômen là ước lượng mô phỏng. Không dùng chúng để kết luận tải trọng thực của ABB.
7. Phôi demo là tấm đặc, đường V trên mặt; không được gọi đó là hình học rãnh hàn thực.

## 3. Dữ liệu đầu vào và cấu hình

Tạo cấu hình riêng cho quét camera, có kiểm tra tính hợp lệ, đơn vị và nguồn thông số. Nên dùng YAML; các tên dưới đây là yêu cầu ngữ nghĩa, có thể điều chỉnh theo quy ước repo.

| Nhóm | Trường cần có |
|---|---|
| Robot | URDF/SRDF, planning group, base/flange/camera link, joint limits, giới hạn vận tốc/gia tốc, cấu hình bắt đầu và kết thúc. |
| Cảnh | Pose bàn, kích thước bàn, pose phôi, CAD/mesh và đơn vị, đồ gá/vật cản, vùng quan tâm. |
| Camera | Nội tại hoặc FOV, khoảng đo, kích thước vỏ, gá, tải/trọng tâm, `T_flange_camera`, trạng thái giả định/đã hiệu chuẩn. |
| Bán cầu | R, danh sách α, bước cung tối đa, số điểm tối thiểu chẵn, góc pha từng vòng, có/không điểm đỉnh. |
| Hướng nhìn | `look_at=table_center` hoặc ROI; tập góc roll được thử; quy tắc liên tục orientation. |
| Khả thi | Khoảng hở collision, biên giới hạn khớp, chuẩn hóa Jacobian, ngưỡng cảnh báo/loại, ngân sách và seed IK. |
| Chuyển động | Chế độ dừng–chụp, planner chuyển tiếp, giới hạn vận tốc/gia tốc, thời gian ổn định, thời gian thu ảnh giả định. |
| Độ phủ | Toàn bề mặt hay ROI/đường hàn, mật độ lấy mẫu, góc nhìn hợp lệ, số góc quan sát tối thiểu, mục tiêu độ phủ. |
| Điều chỉnh | Phạm vi thử roll/pha vòng; có cho phép đổi α/R hay không; chế độ giữ vòng nghiêm ngặt hay thích nghi. |
| Tái lập | Random seed, phiên bản cấu hình, run ID, nguồn mesh/camera và thư mục kết quả. |

Defaults hình học để đối chiếu:

```yaml
hemisphere:
  radius_m: 0.328
  polar_angles_deg: [15, 30, 45, 60, 75]
  max_arc_step_m: 0.060
  min_points_per_ring: 4
  even_points: true
  initial_phase_deg: 0.0
  include_pole: false
  mode: strict_rings
  allow_radius_change: false
  allow_polar_angle_change: false
camera_orientation:
  look_at: table_center
  roll_candidates_deg: [0, 30, -30, 60, -60, 90, -90, 180]
execution:
  mode: stop_and_capture
  return_to_start: true
  hardware_enabled: false
```

Đây là cấu hình khởi tạo ý tưởng, không khẳng định mọi pose sẽ hợp lệ. Nếu 328 mm không phù hợp, vẫn xuất chẩn đoán cấu hình này và một phương án thay thế riêng; không tự sửa R rồi gọi đó là kết quả của R = 328 mm.

Thông số chưa biết: dùng proxy có ghi rõ khi đủ để tiếp tục mô phỏng. Thiếu camera profile thì có thể hoàn thành hình học/động học nhưng phải đánh dấu chất lượng ảnh là chưa đánh giá. Không đặt ngưỡng độ phủ, khoảng hở hoặc giới hạn gia tốc là “thông số hãng” khi chỉ là giả định.

### 3.1. Xác định tâm mặt bàn đúng

Trong cảnh demo hiện tại:

- Tâm khối bàn: `[0.88, 0, 0.555]` m.
- Kích thước bàn: `[0.65, 0.55, 0.15]` m.
- Tâm mặt trên bàn: **O = `[0.88, 0, 0.630]` m** khi bàn không quay.
- Tâm tấm phôi: `[0.88, 0, 0.640]` m; kích thước tấm `[0.45, 0.40, 0.02]` m.

Phải tính O từ pose/kích thước bàn, không đồng nhất `table_center`, `workpiece_origin` và tâm bán cầu. Nếu bàn nghiêng, quay cả pháp tuyến và cơ sở mặt bàn theo pose bàn.

R là khoảng cách đến tâm bàn. Khoảng cách camera–bề mặt phải tính riêng. Ví dụ camera lý tưởng ở đỉnh R = 328 mm và mặt phôi cao 100 mm so với O thì khoảng cách dọc trục đến mặt đó là 228 mm. Khoảng đo hãng có thể dùng mốc khác tâm quang học, cần đổi mốc đúng.

Camera tham chiếu cũ là Zivid 2+ MR60, chưa chốt thiết bị thật. Datasheet revision 1.3 ghi khoảng khuyến nghị 300–1100 mm, tối ưu 350–900 mm. Nếu dùng profile này, gắn nhãn tham chiếu và kiểm tra từng vùng bề mặt thay vì chỉ kiểm tra R.

## 4. Hình học bán cầu và tư thế camera

Chọn hệ thuận tay phải gồm hai vector đơn vị u, v nằm trên mặt bàn và n là pháp tuyến đi lên. O là tâm mặt bàn. Với α đo từ n:

```text
r_i = R * sin(alpha_i)
h_i = R * cos(alpha_i)
C_i = O + h_i * n
N_i = max(N_min_even, 2 * ceil(pi * r_i / s_max))
phi_ij = phase_i + 2*pi*j/N_i, j = 0,...,N_i-1
P_ij = O + h_i*n + r_i*(cos(phi_ij)*u + sin(phi_ij)*v)
```

- Đỉnh nón ở O; α là góc giữa n và OP; góc mở toàn phần là 2α.
- CP vuông góc n. Không lấy góc CP với n làm α.
- Đổi độ sang radian một lần rõ ràng; xử lý sai số làm tròn tại ceil khi thương sát số nguyên.
- Với defaults, N phải lần lượt bằng **10, 18, 26, 30, 34**, tổng **118 ứng viên chụp**, chưa tính các biến thể roll/IK.
- R tăng thì số điểm tăng theo bậc thang khi giữ s_max; đây là giữ mật độ theo chiều dài cung, chưa phải quy tắc tối ưu độ phủ ảnh.
- Bước giữa các vòng cũng ảnh hưởng độ phủ. Không chỉ tăng điểm trên từng vòng rồi kết luận toàn bán cầu được phủ.
- α = 0 là một điểm đỉnh, không phải vòng với N điểm trùng nhau; mặc định không thêm. Nếu bật, báo riêng, không ép số lượng chẵn cho điểm đỉnh.
- α = 90° có h = 0; chỉ giữ nếu hình học vỏ camera/gá và cảnh cho phép. Không tự coi vòng sát mặt bàn là hợp lệ.

Tạo đầy đủ pose camera:

1. Chọn điểm nhìn Q: mặc định O; chế độ ROI dùng điểm cấu hình độc lập với tâm bán cầu.
2. Trục optical +Z theo `(Q-P)/||Q-P||`, +X sang phải, +Y xuống ảnh nếu dùng quy ước CV.
3. Tạo cơ sở quay trực chuẩn; xử lý khi vector up song song hướng nhìn. Giữ orientation liên tục, tránh flip do cách dựng look-at hoặc dấu quaternion.
4. Thử roll quanh optical Z khi ứng dụng cho phép. Roll có thể cải thiện cấu hình nhưng không bảo đảm thoát kỳ dị; vẫn kiểm tra FOV, projector, vỏ camera và dây.
5. Nếu IK chạy ở flange, dùng `T_base_flange = T_base_camera * inverse(T_flange_camera)`; không gửi pose optical trực tiếp vào solver của mỏ hàn.
6. Kiểm tra FK ở đúng camera optical frame. Có thể lập nhóm IK tip camera hoặc chuyển đổi flange nhất quán.

## 5. Phân loại khả thi tại điểm chụp

Lưu mọi ứng viên và lý do, kể cả ứng viên bị loại. Không chỉ xuất các pose đã thành công.

Các lớp đánh giá độc lập:

1. **Quang học/hình học:** ROI trong FOV, trong khoảng đo, không bị mesh che; góc nhìn phù hợp tiêu chí cấu hình.
2. **Động học:** giải IK nhiều seed, thu thập các nghiệm khác nhau trong giới hạn khớp, xác nhận bằng FK.
3. **Va chạm:** robot, tự va chạm, camera, gá, bàn, phôi và đồ gá; tính khoảng hở nếu backend hỗ trợ.
4. **Gần giới hạn/kỳ dị:** biên khớp, sigma nhỏ nhất và condition number của Jacobian chuẩn hóa.
5. **Khả năng kết nối:** có đường từ cấu hình trước tới nghiệm này và tới các điểm tiếp theo hay không.

Gợi ý mã trạng thái: `accepted`, `near_singularity`, `near_joint_limit`, `collision`, `insufficient_clearance`, `ik_search_failed`, `out_of_range`, `out_of_fov`, `occluded`, `transition_failed`, `not_evaluated`.

Một ứng viên có thể có nhiều lý do. IK không hội tụ trong ngân sách tìm kiếm phải ghi `ik_search_failed`, không khẳng định toán học là ngoài tầm với. Pose đạt được nhưng không nối được đường là `transition_failed`.

### 5.1. Phát hiện gần kỳ dị

Với Jacobian hình học xếp `[v; omega]`, tại optical frame/reference point đã công bố:

```text
J_scaled = [ J_v / L_characteristic ; J_omega ]
sigma_min = smallest_singular_value(J_scaled)
kappa = sigma_max / sigma_min
```

Giữ `L_characteristic` cố định và ghi trong báo cáo; có thể bắt đầu từ 1,5 m để đối chiếu mô hình cũ. Không trộn ngưỡng của Jacobian chưa chuẩn hóa với Jacobian đã chuẩn hóa, hoặc các reference point khác nhau.

- Có mức cảnh báo và mức loại, cùng kiểm tra vận tốc khớp của quỹ đạo cụ thể.
- Chọn ngưỡng mô phỏng dựa trên khảo sát mô hình và ghi rõ căn cứ; không gọi là ngưỡng ABB chính hãng.
- Kiểm tra tại pose và toàn bộ đường chuyển tiếp, không chỉ lúc chụp.
- Không dùng riêng một góc khớp, ví dụ q5 gần 0, để thay thế đánh giá đầy đủ.
- Damped least squares giúp ổn định giải số nhưng không biến một cấu hình kỳ dị thành cấu hình tốt; giảm tốc cũng không xóa kỳ dị.

## 6. Lập đường và xử lý điểm khó

Mặc định chụp từng điểm: camera cần ở đúng pose khi chụp, nhưng đoạn chuyển tiếp được phép rời mặt cầu/vòng tròn. Không ép đường thẳng Cartesian hoặc chạy trọn vòng liên tục nếu không cần.

Ưu tiên xử lý:

1. Thử roll và nhiều nghiệm IK cho cùng điểm.
2. Thử đổi pha **cả vòng** để vẫn giữ chia đều và N chẵn.
3. Chọn chuỗi nghiệm có các đoạn nối khả thi, ưu tiên xa kỳ dị/biên khớp và ít chuyển động.
4. Dùng planner chuyển tiếp theo không gian khớp, có thể qua điểm trung gian đã kiểm tra. Không đơn thuần nối thẳng hai vector khớp rồi coi là đã tránh vật cản.
5. Nếu cấu hình cho phép, thử đổi α hoặc R và xuất thành phương án điều chỉnh rõ ràng.
6. Khi thiếu độ phủ dù đã điều chỉnh trong phạm vi cho phép, báo cần thay bố trí bàn/robot, gá camera hoặc thêm bàn xoay. Bàn xoay là mở rộng sau, không tự thêm cơ cấu chưa có.

Giải pháp chọn nghiệm nên dùng đồ thị/lập trình động hoặc tìm kiếm có backtracking: node là nghiệm IK của pose, edge là đoạn chuyển động đã kiểm tra. Một nghiệm gần điểm trước nhưng gây bế tắc ở điểm sau không nhất thiết là lựa chọn tốt. Có thể giới hạn số nghiệm để thời gian tính hợp lý, nhưng phải báo ngân sách tìm kiếm.

Không wrap góc modulo 2π tùy ý: các khớp ABB trong mô hình có giới hạn hữu hạn; nghiệm tương đương về pose không có nghĩa đường quay đó hợp lệ hoặc dây cho phép.

### 6.1. Giữ yêu cầu vòng tròn/chẵn khi thích nghi

- `strict_rings`: giữ nguyên hình học đã yêu cầu và tập điểm chia đều/chẵn. Điểm chưa giải được phải được báo, không âm thầm loại rồi tuyên bố hoàn thành vòng.
- `adaptive_views`: cho phép loại/thay điểm trong phạm vi cấu hình, giữ liên hệ `original_id -> replacement_id` và kiểm tra lại độ phủ. Báo số chụp thực tế; nếu không còn chia đều/chẵn phải công bố rõ.
- Nếu bắt buộc chẵn cả sau điều chỉnh, lập lại một tập điểm hợp lệ chẵn; không xóa tùy ý một điểm chỉ để sửa parity rồi làm mất vùng phủ.

### 6.2. Tham số thời gian và kiểm tra toàn hành trình

Lập đủ `start/home -> approach -> captures -> retreat -> end/home`; start và end phải là cấu hình hợp lệ được cấu hình hoặc tìm và xác nhận, không mặc định q=0 là an toàn.

- Dùng time parameterization hoặc đa thức có kiểm tra vận tốc/gia tốc. Nếu thiếu giới hạn hãng, dùng giới hạn mô phỏng công bố rõ.
- Với stop-and-capture, vận tốc tại mỗi pose chụp bằng 0; kiểm tra ổn định thực trong mô phỏng.
- Kiểm tra collision, clearance, joint limits và singularity dọc đường. Nêu bước lấy mẫu/tolerance; ưu tiên chia nhỏ thích nghi theo chuyển động khớp/hình học ở vùng khó.
- Kết quả không va chạm tại mẫu không phải chứng minh liên tục tuyệt đối. Nếu backend không có continuous collision checking, ghi giới hạn này.
- Kiểm tra lại sau retiming/smoothing/resampling, theo chính kiểu nội suy controller sẽ thực hiện. Không lập đường một kiểu và replay kiểu khác mà bỏ qua kiểm tra.
- Mô phỏng vật lý bằng bước tích phân như kiến trúc repo; không gán qpos từng frame rồi gọi là robot bám đường bằng động lực học. Có thể có chế độ preview động học riêng và gắn nhãn đúng.

## 7. Độ phủ và điều kiện chụp

Cho phép chọn mục tiêu: toàn bộ bề mặt quan sát được hoặc chỉ ROI/đường hàn. Lấy mẫu mặt theo diện tích hoặc mẫu đường theo chiều dài; không dùng số vertex mesh làm phần trăm diện tích.

Mỗi mẫu đích kiểm tra:

- Nằm phía trước camera, trong ảnh có biên dự phòng và trong khoảng đo.
- Tia nhìn không bị phôi/đồ gá/bàn/vật cản khác chặn; xử lý đúng giao điểm tại chính bề mặt đích.
- Góc giữa pháp tuyến bề mặt và hướng nhìn đáp ứng ngưỡng cấu hình khi có normals đáng tin cậy.
- Nếu có hình học projector của structured light, kiểm tra cả đường chiếu. Nếu thiếu, báo `projector_visibility_not_evaluated`.
- Đếm số góc nhìn hợp lệ và, nếu yêu cầu, độ khác biệt hướng nhìn; nhiều ảnh gần trùng hướng không tương đương nhiều góc độc lập.

Hiển thị phần trăm phủ với mẫu số rõ ràng. Phân biệt phần bị loại khỏi ROI chủ động với phần chưa thấy. Không tự bỏ vùng khó khỏi mẫu số để đạt 100%. Mặt tiếp xúc bàn không được mặc định quan sát được từ bán cầu trên.

Độ phủ hình học không khẳng định phản xạ kim loại, độ nét, SNR hay chất lượng tái dựng thật. Tham số s_max và khoảng α là biến lập kế hoạch; chỉ chọn số ảnh cuối sau khi đánh giá độ phủ, không tuyên bố chụp càng nhiều luôn càng tốt.

Giao thức dừng–chụp mô phỏng:

```text
đến pose -> đạt sai số/tốc độ ổn định liên tục
-> capture_ready(view_id) -> trigger/thu ảnh
-> acquisition_done(view_id) -> chuyển pose tiếp theo
```

Dùng xác nhận hoàn tất khi tích hợp thiết bị thật; có timeout và trạng thái lỗi. Timer chỉ là mô phỏng có ghi nhãn. Lưu pose thực tại thời điểm thu, không chỉ pose mục tiêu.

## 8. Trực quan hóa cần hoàn thành

Ưu tiên mở rộng RViz/MuJoCo hiện có, tránh xây một web app khác nếu không cần. Cần có ảnh/video hoặc viewer chứng minh các trạng thái dưới đây.

| Thành phần | Hiển thị tối thiểu |
|---|---|
| Cảnh 3D | Toàn robot ABB, vỏ camera/gá, bàn, phôi, đồ gá; trục base/table/flange/optical. |
| Hình học | Bán cầu, O, pháp tuyến n, vòng chụp, C/r/h/α của vòng đang chọn. |
| Điểm ứng viên | ID vòng/điểm, trạng thái có màu và nhãn; giữ hiện được các điểm bị loại. |
| Camera | Optical axes, frustum gần/xa, hướng nhìn, vùng đích, góc roll. |
| Khả thi | Trạng thái tại pose; không vẽ một hình cầu tầm với danh nghĩa rồi coi mọi hướng đều đạt được. |
| Độ phủ | Bề mặt/ROI chưa phủ, phủ một lần, phủ nhiều góc; hiển thị mẫu số và ngưỡng. |
| Đường đi | Đường tâm camera thực, phân biệt đoạn chuyển tiếp và điểm chụp; hoạt ảnh toàn robot. |
| Đồ thị | q, dq, ddq; sigma_min/kappa; clearance; marker thời điểm chụp và ngưỡng cấu hình. |

Điều khiển tối thiểu: chọn điểm, chạy/tạm dừng, tốc độ xem, hiện/ẩn frustum/bán cầu/điểm lỗi, đổi cấu hình R/α/bước cung và chạy lại kế hoạch. Có thể thông qua YAML + CLI và chọn điểm qua ID; không cần ép mọi tham số thành slider nếu làm phức tạp kiến trúc.

Khi sửa R hoặc cảnh, kết quả IK/collision/coverage cũ phải mất hiệu lực. Nếu chỉ cập nhật hình học để preview, hiện trạng thái “chưa tính lại”, không giữ điểm xanh hợp lệ từ lần trước.

## 9. Tổ chức mã và dữ liệu bàn giao

Ưu tiên module riêng dưới `abb_irb1520id/camera_scan/` hoặc cấu trúc tương đương theo repo. Dùng chung model/assets và hàm có thể tái sử dụng; tách output khỏi demo hàn. Nếu refactor helper chung, chạy regression demo cũ.

Các trách nhiệm cần tách rõ:

```text
config/schema
camera + scene model
hemisphere candidate generator
camera pose / frame transforms
IK candidate evaluator
transition planner + sequence selection
visibility / coverage
time parameterization + trajectory validation
capture state machine
viewer / reports / exports
```

Các file bàn giao tối thiểu cho mỗi run:

| File | Nội dung |
|---|---|
| `resolved_config.yaml` | Toàn bộ cấu hình đã resolve, đơn vị, giả định và camera profile. |
| `manifest.json` | Run ID, phiên bản/hash config/model, nguồn assets, seed, phiên bản phần mềm. |
| `candidate_views.csv` | Mọi điểm hình học, vòng, α/φ/R, trạng thái và lý do. |
| `ik_candidates.json` | Các biến thể roll/nghiệm IK, sai số FK, margins, singularity metrics, lý do loại. |
| `selected_views.json` | Thứ tự chụp, pose optical/flange, góc khớp, liên hệ điểm gốc/thay thế. |
| `joint_trajectory.csv` | Thời gian, q/dq/ddq, phase; thứ tự khớp rõ ràng. |
| `capture_events.csv` | view_id, thời điểm ready/trigger/done, kết quả và pose thực liên quan. |
| `capture_waypoints.json` | Pose mục tiêu/thực, `T_base_camera`, cấu hình camera và timestamp thu. |
| `coverage.json` | Định nghĩa ROI/mẫu số, độ phủ, vùng còn thiếu và các kiểm tra chưa thực hiện. |
| `validation.json` | Kiểm tra pose/toàn đường, ngưỡng, điểm xấu nhất, sampling và giả thiết động lực học. |
| `summary.json` | Requested/planned/executed counts, kết quả từng giai đoạn, thời gian, lỗi/cảnh báo. |
| `overview.png`, `trajectory_report.png` | Cảnh, trạng thái điểm và đồ thị đủ đọc để kiểm tra. |
| `README_VI.md` | Lệnh tái lập, thay cấu hình, mở viewer và giới hạn thực tế. |

Chuẩn nội bộ: m, rad, s. Header CSV ghi đơn vị; UI có thể hiển thị mm/độ. Ma trận `T_A_B` biến đổi tọa độ từ B sang A. Chọn một thứ tự quaternion và ghi rõ; nên theo ABB/ROS hiện tại là `qx,qy,qz,qw`, chú ý demo SR5 có dữ liệu `qw,qx,qy,qz`.

Không dùng một cờ `success=true` để che việc thiếu điểm. Tách ít nhất `geometry_valid`, `trajectory_valid`, `coverage_target_met`, `simulation_completed`; thêm `hardware_validated=false`. Run thất bại vẫn phải để lại chẩn đoán có cấu trúc, không đọc nhầm output cũ.

## 10. Trình tự thực hiện

### Giai đoạn A — Kiểm kê và nền mô hình

- Đọc AGENTS.md nếu có, README, URDF/SRDF, planner và controller.
- Ghi hiện trạng repo, dependency, các frame và giả định.
- Tách chế độ camera khỏi mỏ hàn; mặc định mô hình camera thay mỏ theo demo tham chiếu. Nếu muốn gắn đồng thời, phải có hình học/tải riêng và kiểm tra lại.
- Xác định O/n từ bàn; cấu hình phôi, camera, giả thiết tải và phép biến đổi gá.
- Kiểm tra FK của optical frame nhất quán giữa MoveIt và MuJoCo.

Đầu ra: cấu hình có nguồn, robot/cảnh camera hiển thị đúng; demo hàn cũ vẫn hoạt động.

### Giai đoạn B — Sinh và hiển thị các vòng

- Sinh 118 điểm mặc định; kiểm tra hình học, parity, spacing và các trường hợp đỉnh/xích đạo.
- Dựng pose camera có roll và xử lý look-at suy biến.
- Hiển thị điểm ứng viên/frustum; ở giai đoạn này chưa tô chúng thành “robot đạt được”.

Đầu ra: tập ứng viên và viewer hình học có thể tái lập.

### Giai đoạn C — Khả thi, kỳ dị và độ phủ

- Giải IK nhiều seed/roll, lọc và lưu nhiều nghiệm hợp lệ.
- Kiểm tra FK, bounds, collision/clearance và Jacobian chuẩn hóa.
- Kiểm tra visibility/range/FOV và tạo bản đồ phủ.
- Xuất danh sách điểm bị loại và lý do; không dừng toàn báo cáo chỉ vì một điểm thất bại.

Đầu ra: bản đồ khả thi có dữ liệu tính thật và độ phủ hình học, không phải màu gán minh họa.

### Giai đoạn D — Chọn chuỗi và lập chuyển động

- Chọn nghiệm cùng các đoạn nối kiểm chứng được; thử phase/roll, backtrack khi cần.
- Lập home/approach/capture/retreat/return, gán thời gian và kiểm tra toàn đoạn.
- Với strict_rings không hoàn thành được, xuất chẩn đoán; tạo phương án adaptive riêng khi được cấu hình.

Đầu ra: trajectory có trạng thái rõ ràng, các đường chuyển tiếp không teleport và không nhảy nhánh tức thời.

### Giai đoạn E — Chạy mô phỏng và bàn giao

- Chạy MuJoCo headless, kiểm tra bám đường và điều kiện ổn định tại điểm chụp.
- Kết nối luồng ROS hiện có nếu phù hợp; xác nhận trạng thái hiển thị là joint state đo trong mô phỏng.
- Xuất dữ liệu, đồ thị, ảnh/video ngắn và README; chạy regression demo hàn theo phạm vi thay đổi.
- Báo điểm chưa đạt, nguyên nhân và những thông số phần cứng cần thay trước khi tích hợp thật.

## 11. Bộ kiểm thử và tiêu chí nghiệm thu

Các ca kiểm thử phải kiểm tra hành vi và sai lỗi có ý nghĩa; không chỉ lặp lại công thức triển khai.

| Nhóm | Tiêu chí |
|---|---|
| Hình học | Defaults cho N = 10/18/26/30/34 và tổng 118; `||P-O||=R`, cùng vòng có cùng h, bước cung không vượt s_max trong tolerance. |
| Tham số | Đổi R/bước cung làm dữ liệu cập nhật đúng; N không giảm khi tăng R cùng α/s; bắt input âm, góc ngoài miền, N_min lẻ hoặc vector normal không hợp lệ. |
| Frames | Bàn tịnh tiến/quay làm bán cầu biến đổi đúng; đổi offset gá làm flange target thay đổi đúng nhưng optical target giữ nguyên. |
| Orientation | Hướng +Z đúng Q-P; ma trận trực chuẩn det=+1; không NaN/flip tại vùng gần đỉnh; quaternion quy ước thống nhất. |
| IK | Có ca đạt và ca tìm kiếm thất bại; báo đúng `ik_search_failed`; FK đối chiếu độc lập ở optical frame; không vượt joint bounds. |
| Kỳ dị | Tìm cấu hình kỳ dị/gần kỳ dị bằng mô hình thực đang dùng; kiểm tra cảnh báo/loại và cứu bằng roll/nhánh khác khi thực sự tồn tại; không tạo một q5=0 rồi mặc định đó là bằng chứng. |
| Chuyển tiếp | Ca hai đầu hợp lệ nhưng đoạn nối ban đầu gặp vật cản hoặc gần kỳ dị: phải phát hiện, lập lại đường hoặc báo thất bại. |
| Giới hạn | Quỹ đạo thực thi không vượt q/dq/ddq cấu hình; test góc gần giới hạn để bắt lỗi wrap 2π. |
| Coverage | Thêm vật che hoặc ROI ngoài FOV phải làm độ phủ giảm; vùng khó vẫn nằm trong mẫu số; loại điểm phải tính lại phủ. |
| Bán kính 328 mm | Báo kết quả thật cho scene/camera đã chọn. Nếu vi phạm khoảng đo/va chạm, không lặng lẽ tăng R hoặc bỏ kiểm tra để đạt PASS. |
| Capture | Chỉ phát ready khi đạt ổn định; lỗi/timeout không tạo ảnh thành công giả; pose thực/timestamp gắn đúng view_id. |
| Chu kỳ | Có start tới điểm đầu và đường về; không reset qpos để chứng minh hoàn thành chu kỳ. |
| Tái lập | Cùng config/seed tái lập hình học và giải thích được kết quả planning; run lỗi không dùng file thành công cũ. |
| Regression | Các lệnh demo hàn cũ và định dạng output cũ vẫn hoạt động khi có thay đổi phần dùng chung. |

Điều kiện bàn giao:

1. Có lệnh chạy từ repository root để sinh kế hoạch, kiểm chứng headless, xem 3D và xuất báo cáo; chỉ ghi lệnh sau khi thực sự chạy được.
2. Cấu hình gốc 328 mm có kết quả đầy đủ dù là không khả thi; chỉ kết luận không khả thi trong phạm vi phương pháp/ngân sách đã thử.
3. Có ít nhất một kịch bản hoàn thành toàn chu kỳ nếu mô hình cho phép. Nếu phải thay R, α hoặc bố trí, cung cấp cấu hình thay thế riêng và bảng khác biệt. Không sửa hình học robot, giới hạn khớp hoặc vô hiệu hóa collision để tạo kết quả đẹp.
4. Có minh chứng điểm khó được xử lý hoặc báo đúng nguyên nhân, và vùng phủ còn thiếu được trình bày rõ.
5. Báo số điểm yêu cầu, số điểm khả thi, số điểm thực chụp, độ phủ và tổng thời gian; tách thời gian chuyển động/ổn định/thu ảnh.
6. Không tuyên bố độ chính xác, tải trọng hoặc an toàn phần cứng từ mô hình ước lượng.

## 12. Cách làm việc và báo cáo cuối cho người dùng

- Tiến hành tự chủ với thông tin trong repo; chỉ hỏi những dữ liệu còn thiếu làm thay đổi yêu cầu vật lý. Có thể tiếp tục phần độc lập với dữ liệu đang chờ.
- Chưa cần xây hệ thống camera thật hoặc thêm bàn xoay vào phiên bản này. Không mở rộng sang hàn tự động/tái dựng 3D ngoài nhiệm vụ.
- Ưu tiên giải pháp phù hợp stack hiện tại. Nếu phải thêm thư viện, ghi mục đích, phiên bản và lệnh cài có thể tái lập.
- Các chỉnh sửa nằm trong scope quét camera và helper thực sự cần dùng chung; giữ lịch sử/giả định nguồn mô hình.
- Khi kết thúc, báo: những gì đã triển khai; lệnh đã kiểm tra; kết quả cấu hình 328 mm; phương án thay thế nếu có; test đã chạy; hạn chế và dữ liệu cần hiệu chuẩn thật.
- Nếu thiếu dữ liệu để khẳng định một tiêu chí, ghi `not_evaluated` hoặc thiếu đầu vào cụ thể, không đánh dấu đạt.

## 13. Tài liệu tham chiếu

Ưu tiên mã và tài liệu trong repository để hiểu triển khai hiện tại. Các nguồn dưới đây dùng đối chiếu nguyên lý/thông số, không có nghĩa tất cả công cụ hoặc camera này đã được tích hợp:

- [Mô hình cộng đồng ABB IRB1520ID đã dùng trong repo](https://github.com/work-r-labs/robots/tree/ab6aa489855256de07ba46c7b45887fdbc42b607/library/ABB/IRB1520ID_4_150_v1).
- [Modern Robotics: Singularities](https://modernrobotics.northwestern.edu/nu-gm-book-resource/5-3-singularities/).
- [MoveIt: Planning Scene](https://moveit.picknik.ai/main/doc/examples/planning_scene/planning_scene_tutorial.html).
- [MoveIt: Realtime Servo và xử lý gần kỳ dị](https://moveit.picknik.ai/main/doc/examples/realtime_servo/realtime_servo_tutorial.html).
- [Zivid 2+ MR60 datasheet](https://www.zivid.com/hubfs/User%20guides%20and%20datasheets/Zivid%202%2B%20MR60%20Datasheet.pdf).
- [Zivid: Hand–eye calibration](https://support.zivid.com/en/2026.07/camera/api-reference/hand-eye-calibration.html).

Khi áp dụng API, đối chiếu với phiên bản cài trong repo; tài liệu nhánh main/latest có thể khác ROS 2 Jazzy và MoveIt đang dùng.
