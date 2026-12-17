# Tính toán ABB IRB 1520ID theo quy trình ROKAE SR5

Bộ tính toán ngày 08/12/2026 cho mô hình ABB trong repository `weldcom`.
Xem [tổng quan và cách chạy mô phỏng](../README.md). Báo cáo PDF nằm tại
[`../output/pdf/ABB_IRB1520ID_Dong_hoc_va_mo_phong.pdf`](../output/pdf/ABB_IRB1520ID_Dong_hoc_va_mo_phong.pdf).

## Các phần được bổ sung

- `model.py`: FK bằng tích biến đổi URDF; FK D-H tiêu chuẩn; Jacobian hình học;
  IK bán giải tích một ẩn q6 và IK số độc lập bằng SVD có damping/giảm bước.
- `validate.py`: đối chiếu D-H, URDF, MuJoCo và sai phân; thử 200 cấu hình ngẫu
  nhiên và 6 cấu hình đặc biệt; giải và so sánh đủ 2.571 pose đường V bằng hai
  bộ giải độc lập với KDL.
- `render_motion.py`: GIF phát nhanh khoảng 8 lần từ trạng thái đo của mô phỏng
  vật lý, không thay thế tích phân vật lý bằng phát lại góc.
- `export_report.py`: báo cáo PDF tiếng Việt gồm suy diễn, ví dụ, đồ thị và nguồn.

## Quy ước D-H

`Ai = Rz(theta_i) Tz(d_i) Tx(a_i) Rx(alpha_i)`, theta theo góc URDF:

| i | a (m) | d (m) | alpha (độ) | theta |
|---|---:|---:|---:|---|
| 1 | 0.160 | 0.453 | 90 | q1 |
| 2 | 0.590 | 0 | 0 | q2 + 90° |
| 3 | 0.200 | -0.000676 | -90 | q3 |
| 4 | 0 | -0.723 | 90 | q4 |
| 5 | 0 | 0.000676 | 90 | q5 |
| 6 | 0 | 0.189629 | 0 | q6 |

Frame 0 trùng base. Frame 6 D-H **không trùng flange**. Phải dùng:

```text
C = T_DH6,link6 = [[0,0,1,0], [0,-1,0,0], [1,0,0,0], [0,0,0,1]]
T_base,TCP = A1 A2 A3 A4 A5 A6 C Ry(1.57) Tz(0.18)
```

Giữ chính xác `1.57` rad của nguồn, không tự đổi sang pi/2. Mỏ 180 mm là giả định
của demo. Các trục dương khớp URDF lần lượt là +Z, +Y, +Y, +X, +Y, +X, cùng chiều với bộ điều khiển ABB
(J2+ đổ ra trước, J3+ gập xuống, J5+ gập xuống). Bảng D-H trên được suy cho chiều trục cũ của nguồn
(-Y, -Y, -X, -Y), nên trong mã dùng `theta_i = s_i q_i + offset_i` với `s = [1,-1,-1,-1,-1,1]`.
Giới hạn J5: ±135° theo product spec ABB 3HAC090443 Rev. E và datasheet 2024. Brochure cũ ROB0214EN_E ghi -90°..+135°, không dùng.
Độ lệch cổ tay 0.676 mm thuộc mô hình cộng đồng, chưa được xác nhận với CAD/robot
thật. Không thay mô hình này bằng cổ tay cầu lý tưởng rồi dùng để so sai số.

## Động học ngược

Cách làm theo `Weldcom_2026/sr5_analytic/ik_giai_tich.py`, nhưng suy lại hình học
ABB: bỏ phép gá mỏ để nhận `(R,p)` của link6; với mỗi q6 đặt
`W = R Rx(-q6)`, `y5 = W[:,1]`, `P = p - 0.189629 R[:,0] + 0.000676 y5`.
Từ P giải hai nhánh vai và hai nhánh khuỷu; điều kiện còn lại là
`(R03.T @ W)[0,1] = 0`, tìm nghiệm một chiều bằng Brent.
Hai góc cổ tay còn lại tính từ các phần tử ma trận.

Đây là **bán giải tích**: vẫn có bước tìm nghiệm số một ẩn. Quét hữu hạn có thể
bỏ sót nghiệm tiếp xúc hoặc các nhánh hẹp. Khi không tìm được nghiệm, mã tăng
mật độ quét tối đa 5.760 khoảng; vẫn không tuyên bố tìm đủ mọi nghiệm. Mọi nghiệm
trả về đều qua giới hạn khớp và kiểm tra FK vị trí/hướng. Các nghiệm quay khác
nhau 2pi được giữ riêng nếu hợp lệ; chọn nhánh gần seed theo khoảng cách góc
thực để tránh bước nhảy qua giới hạn.

IK số dùng sai số Log(Rd R.T), Jacobian trong base, SVD damping, line search và
giới hạn khớp. Đây là bộ giải độc lập để kiểm chứng, không phải bản sao nội bộ KDL.
Không hội tụ được báo lỗi; bộ giải cục bộ có thể thất bại ở một pose có nghiệm.
Các hàm IK độc lập không kiểm tra va chạm. Mô phỏng dùng CSV KDL đã kiểm tra mesh.

## Chạy từ gốc weldcom

```bash
# FK và các nghiệm IK cho một cấu hình mẫu; không cần ROS
.venv-ros-mujoco/bin/python abb_irb1520id/kinematics/model.py 10 30 -60 20 -70 15 --ik

# Lập lại đường MoveIt, chạy vật lý, kiểm tra FK/IK và tạo GIF/đồ thị
bash abb_irb1520id/kinematics/run.sh --replan

# Mở mô phỏng tương tác như ROKAE
bash abb_irb1520id/view.sh --rate 2

# Luồng ROS 2 action + MuJoCo + RViz hiện có
bash abb_irb1520id/run_ros.sh --view --rviz --rate 2 --keep-open
```

Bản kết quả đã lưu trên GitHub ở [reference_results/kinematics](../reference_results/kinematics/).
Khi chạy lại, kết quả mới ở `../results/kinematics/`: `validation.json`, `examples.json`,
`standard_dh.csv`, `ik_comparison.csv`, hai CSV nghiệm IK độc lập, bốn đồ thị PNG,
`simulation_preview.png` và `abb_welding_simulation.gif`.

Để xuất PDF, dùng Python có `reportlab` và font DejaVu Sans:

```bash
# Cài vào môi trường Python bạn dùng cho xuất PDF nếu chưa có
python -m pip install -r abb_irb1520id/kinematics/requirements-report.txt
python abb_irb1520id/kinematics/export_report.py
```

Script xuất PDF đọc JSON/PNG đã kiểm tra; cần chạy sau bước validation và render.
`run.sh` tự xuất PDF nếu `REPORT_PYTHON` (hoặc Python mô phỏng) có reportlab.

## Kết quả và giới hạn

Lần chạy ngày 08/12/2026 dùng MuJoCo 3.12.0. Xem số đo chính xác trong JSON/PDF,
không dùng số đo mô phỏng làm thông số độ chính xác hãng. Đường V kéo dài
128.406 s; phép thử vật lý giữ cuối thêm 1 s. Sai số bám TCP cực đại khoảng
0.01563 mm; không ghi nhận va chạm robot, vượt giới hạn hay bão hòa mômen trong
lần chạy này. Sai số FK của nghiệm IK bán giải tích trên đường V cỡ 10^-12 mm.

Khối lượng/quán tính/mômen vẫn là ước lượng của demo cũ. Đường dùng tiến độ
bậc ba và nội suy góc tuyến tính: chưa bảo đảm gia tốc liên tục. Kiểm tra va chạm
lấy mẫu không chứng minh liên tục. Chưa mô phỏng hồ quang, nhiệt hoặc nóng chảy.
Lượt này chạy lại MoveIt và MuJoCo độc lập; không tính số liệu ROS 2 cũ là phép
thử action mới.

## Nguồn tham khảo trong hai thư mục

- ROKAE FK/Jacobian: `weldcom/rokae_sr5/forward_kinematics/fk.py`.
- Cách gán/kiểm tra D-H: `weldcom/rokae_sr5/project_report/draw_standard_dh.py`.
- IK một ẩn: `Weldcom_2026/sr5_analytic/ik_giai_tich.py`.
- Vật lý: `weldcom/rokae_sr5/simulation/mujoco/simulate.py`.
- ABB: URDF/STL và pipeline hiện có trong cả hai thư mục; giữ giấy phép ở
  `../assets/LICENSE`, manifest ở `../generated/sources.json`.
- [ABB IRB 1520ID chính hãng](https://www.abb.com/global/en/areas/robotics/products/robots/articulated-robots/medium-robots/irb-1520id).
