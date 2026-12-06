# Tính động lực học SR5 và đối chiếu giải tích

Bộ tính bổ sung cho mô hình SR5 đang có, gồm robot trần (`bare`), robot gắn mỏ 0,35 kg (`torch`) và robot gắn camera 1 kg + gá 0,15 kg (`camera`). Cùng một trạng thái được tính bằng **Lagrange độc lập từ URDF** và **động lực học nghịch MuJoCo từ MJCF**. Mã Lagrange không gọi hàm động học hay động lực học MuJoCo.

Đọc [hướng dẫn PDF từng bước](report/main.pdf) hoặc [chương LaTeX](report/chuong/dong-luc-hoc.tex). Phần này cũng đã được bổ sung thành Chương 4 trong báo cáo chính. Các công thức và số liệu dùng chiều góc URDF, đơn vị kg, m, rad, s và N.m.

## Tính một trạng thái bất kỳ

Chạy từ thư mục gốc Weldcom. Tính trọng lực ở tư thế mẫu:

```bash
.venv-ros-mujoco/bin/python sr5_dynamics/calculate.py --model torch
```

Tính đầy đủ ví dụ trong báo cáo:

```bash
.venv-ros-mujoco/bin/python sr5_dynamics/calculate.py \
  --model torch --q-deg 0 30 -60 0 -90 0 \
  --qd 0.20 -0.15 0.10 0.25 -0.20 0.30 \
  --qdd 0.30 -0.20 0.15 -0.10 0.25 -0.30
```

Kết quả mômen khớp, gồm armature và damping, không ngoại lực:

```text
[0.604537, -38.870382, 18.276870, 3.713413, -0.050999, 0.056674] N.m
```

Thêm `--wrench 10 0 0 0 0 0` để xét lực 10 N theo +X của hệ đế tác dụng **lên robot** ở điểm cách mặt bích 0,18 m theo z mặt bích. Có thể đổi điểm đặt bằng `--point-flange x y z`. Các số đầu vào `--qd`, `--qdd` dùng rad/s và rad/s²; chỉ `--q-deg` dùng độ. Đổi `--model bare` hoặc `--model camera` để so sánh tải ở cùng trạng thái. Script tính trạng thái, không kiểm tra va chạm hay tính khả thi của một quỹ đạo điều khiển.

## Tái tạo toàn bộ kết quả

```bash
.venv-ros-mujoco/bin/python sr5_dynamics/compare.py --workspace .
.venv-ros-mujoco/bin/python sr5_dynamics/export_report.py
```

Trong bản repo độc lập, thay `sr5_dynamics/` bằng `dynamics/`, thay môi trường Python bằng `.venv-mujoco/bin/python`, và bỏ `--workspace .`. Dữ liệu `inputs/` đã đóng gói nên không cần tải mesh, khởi động ROS hay mở viewer. Phụ thuộc: `mujoco==3.12.0`, NumPy, Matplotlib. Riêng `calculate.py` chỉ cần NumPy.

Nếu thay mô hình/quỹ đạo nguồn, chạy lại `prepare_inputs.py --workspace <thu_muc_workspace_hoac_repo>` trước khi kiểm chứng. Mã trích xuất chỉ hỗ trợ đúng cấu trúc tải cố định hiện có; kiểm tra và cập nhật bộ đọc nếu đổi cấu trúc robot. Không chỉnh `inputs/parameters.json` rồi coi đó là bản sao mới từ nguồn.

Các bản MJCF trong `inputs/` giữ cây body, khớp và inertial của robot, bỏ hình học hiển thị, tiếp xúc, bàn/phôi cố định và vật thử rơi độc lập. Kiểm chứng chính tắt các ràng buộc khớp/tiếp xúc trong mô hình nạp riêng; không sửa cảnh mô phỏng gốc. Tùy chọn `--workspace` kiểm tra thêm sự tương đương với ba cảnh đầy đủ của workspace Weldcom tại cấu hình mẫu.

## Thứ tự tính và các tệp để đối chiếu

1. Đọc khối lượng, COM và đủ sáu phần tử tensor trong `inputs/parameters.json`. Thông số robot lấy từ URDF; tải lấy từ khai báo inertial của MJCF hiện có. Mỏ có COM ở **0,085 m**, khác TCP ở **0,18 m** tính từ mặt bích.
2. Tính các biến đổi, COM trong hệ đế, Jacobi COM và tensor trong hệ đế.
3. Cộng động năng từng khâu để lập `M`; lấy đạo hàm thế năng để lập `g`.
4. Tính đạo hàm `M` theo quy tắc đạo hàm tích, lập Christoffel và `c=C qdot`. Đạo hàm chính là giải tích; sai phân chỉ dùng để kiểm chứng.
5. Tính `tau_rigid = M qddot + c + g` và `tau = tau_rigid + A qddot + B qdot`, với `A=0,01 I` và `B=0,2 I` của mô hình hiện tại. Nếu có ngoại lực, trừ `J.T @ F_external`.
6. Đối chiếu từng hạng với MuJoCo, kiểm tra động lực học thuận, cân bằng công suất, tính đối xứng/xác định dương của `M` và đẳng thức `Mdot - 2C` phản đối xứng.

| Tệp | Nội dung |
|---|---|
| `dynamics.py` | Bộ tính Lagrange độc lập; `dM[k,i,j] = ∂M[i,j]/∂q[k]`, chỉ số Python từ 0. |
| `results/torch_example.json` | Trạng thái mẫu, M, C, dM, từng hạng mômen, COM/Jacobi/tensor/M/g của từng khâu, kết quả MuJoCo và ví dụ lực ngoài. |
| `results/bare_example.json`, `camera_example.json` | Cùng trạng thái với hai cấu hình tải còn lại. |
| `results/*_M.csv`, `*_C.csv` | Ma trận M vật rắn và C tại trạng thái mẫu. |
| `results/manual_comparison.csv` | Điền mômen tính riêng vào `manual_Nm`, lấy `manual_Nm-reference_Nm` ở cột cuối. Cột trống không được tự tính bằng công thức. |
| `results/tee_torques.csv`, `v_path_torques.csv` | Toàn bộ q, qdot, qddot, các hạng mômen, mômen hai bộ tính và sai số theo từng khớp. |
| `results/validation_summary.json` | Sai số, ngưỡng chấp nhận, phiên bản MuJoCo, kiểm tra tensor, đối chiếu cảnh gốc và kết quả tổng. |

52 trạng thái trên mỗi cấu hình, tổng 156 trạng thái, được kiểm tra. Sai số mômen lớn nhất với tensor gốc khoảng `8,67e-8 N.m`. Khi thay duy nhất tensor bằng tensor đã biên dịch của MuJoCo, sai số giảm xuống mức số học. Nguồn sai khác được đo trực tiếp: chuyển `fullinertia` sang trục chính tạo chênh lệch tối đa khoảng `1,04e-7 kg.m²` ở khâu 2. Không che sai khác này bằng cách thay dữ liệu gốc trong phép tính chính.

Phân tích quỹ đạo dùng 882 mẫu phôi T và 1.969 mẫu chữ V, với `numpy.gradient` hai lần theo vectơ thời gian thật, `edge_order=2`. Đây là **ước lượng mômen từ các mẫu IK**, không phải log mômen servo và không bảo đảm gia tốc của phép phát lại tuyến tính. Các bảng JSON/CSV lưu đầy đủ để kiểm tra phương pháp đạo hàm. Thông số robot/tải chưa được kiểm chứng thực nghiệm.

## Nguồn và báo cáo

Công thức tham khảo [Modern Robotics, chương 8.1](https://modernrobotics.northwestern.edu/nu-gm-book-resource/8-1-lagrangian-formulation-of-dynamics-part-2-of-2/) và ánh xạ các đại lượng theo [MuJoCo Computation](https://mujoco.readthedocs.io/en/stable/computation/index.html). Dấu vân tay nguồn mô hình và quỹ đạo nằm trong `inputs/parameters.json`.

Sau khi tính lại, `export_report.py --report-root <thu_muc_bao_cao>` cập nhật chương, bảng và hình; trình biên dịch XeLaTeX hoặc Tectonic tạo PDF từ `report/main.tex`. Chương trình export không tự sửa `main.tex` của một báo cáo khác.
