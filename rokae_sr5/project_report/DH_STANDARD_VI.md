# SR5 — gán trục và bảng DH tiêu chuẩn

Ngày 17/11/2026. Đây là **một cách gán hợp lệ được suy ra từ URDF xMateSR5 đang có trên máy**, không phải bảng DH được ROKAE công bố. Nhiều cách chọn dấu trục/gốc khác nhau có thể biểu diễn cùng một robot.

## Quy ước sử dụng

\[
{}^{i-1}T_i=A_i=R_z(\theta_i)T_z(d_i)T_x(a_i)R_x(\alpha_i).
\]

- Trục dương \(z_{i-1}\) trùng trục quay dương của khớp \(i\).
- \(x_i\) nằm trên pháp tuyến chung giữa \(z_{i-1}\) và \(z_i\). Với hai trục cắt nhau, chọn phương vuông góc mặt phẳng của chúng; với hai trục song song, chọn một đường vuông góc chung phù hợp.
- Gốc \(O_i\) là nơi đường \(x_i\) gặp trục \(z_i\).
- \(y_i=z_i\times x_i\), tạo hệ trục phải.
- \(d_i\) là dịch chuyển có dấu dọc \(z_{i-1}\); \(a_i\) là dịch chuyển có dấu dọc \(x_i\).
- \(\theta_i\) là góc từ \(x_{i-1}\) tới \(x_i\) quanh \(z_{i-1}\); \(\alpha_i\) là góc từ \(z_{i-1}\) tới \(z_i\) quanh \(x_i\), theo quy tắc bàn tay phải.

Nguồn quy ước: [CMU — Denavit–Hartenberg notation](https://www.scs.cmu.edu/~rapidproto/mechanisms/chpt4.html#4.6.3); thứ tự phép biến đổi đối chiếu với [Robotics Toolbox — standard DH](https://petercorke.github.io/robotics-toolbox-python/_modules/roboticstoolbox/robot/DHLink.html).

Trong cách chọn này, hệ {0} trùng base và hệ {6} trùng flange URDF. TCP/camera sẽ được nối bằng phép biến đổi cố định riêng khi gắn dụng cụ.

| Khớp | J1 | J2 | J3 | J4 | J5 | J6 |
|---|---|---|---|---|---|---|
| Trục quay DH | z₀ | z₁ | z₂ | z₃ | z₄ | z₅ |

z₆ là trục của hệ cuối, không phải khớp thứ bảy.

## Hình đã vẽ

- [Tư thế zero URDF — PNG](/home/anhquoc2910/Documents/ChatGPT/Weldcom/sr5_project_report/results/sr5_standard_dh_zero.png).
- [Tư thế zero URDF — SVG](/home/anhquoc2910/Documents/ChatGPT/Weldcom/sr5_project_report/results/sr5_standard_dh_zero.svg).
- [Tư thế gập — PNG](/home/anhquoc2910/Documents/ChatGPT/Weldcom/sr5_project_report/results/sr5_standard_dh_bent.png).
- [Tư thế gập — SVG](/home/anhquoc2910/Documents/ChatGPT/Weldcom/sr5_project_report/results/sr5_standard_dh_bent.svg).
- [Hình làm rõ x₂ trùng đường O₁O₂](/home/anhquoc2910/Documents/ChatGPT/Weldcom/sr5_project_report/results/sr5_dh_x2_alignment.png).
- [Minh họa riêng khớp 2 và 3: mốc zero, góc q và góc θ](/home/anhquoc2910/Documents/ChatGPT/Weldcom/sr5_project_report/results/sr5_joint23_dh_offsets.png).

Mũi tên đỏ: x; xanh: z. Phần phóng to dùng đúng các gốc và hướng trục, không dời gốc để làm hình dễ nhìn. Góc nhìn xiên có thể khiến hai trục vuông góc trong 3D không tạo góc vuông trên hình chiếu.

## Bảng DH

Đặt:

\[
L=\sqrt{400^2+50^2}=403.1128874149275\text{ mm},\quad
\beta=\operatorname{atan2}(400,50)=82.8749836510982^\circ.
\]

| i | θᵢ | dᵢ (mm) | aᵢ (mm) | αᵢ |
|---|---|---:|---:|---:|
| 1 | q₁ | 328 | 0 | −90° |
| 2 | q₂ − β | 0 | L | 180° |
| 3 | q₃ − β | 0 | −50 | −90° |
| 4 | q₄ | 400 | 0 | 90° |
| 5 | q₅ | −136 | 0 | −90° |
| 6 | q₆ | 103,5 | 0 | 0° |

qᵢ là góc khớp theo URDF, θᵢ là góc dùng trong ma trận DH. Khi lập trình, đổi mọi góc sang rad và chiều dài sang m. Không làm tròn β/L khi tính số chính xác.

Các dấu âm có ý nghĩa hình học:

- Chọn x₃ hướng +X ở cấu hình zero, trong khi đoạn O₂→O₃ hướng −X, nên a₃ = −50 mm.
- Chọn z₄ hướng −Y ở cấu hình zero, trong khi O₄→O₅ hướng +Y, nên d₅ = −136 mm.

Hai tham số âm không có nghĩa khâu vật lý có chiều dài âm. Nếu đổi chiều trục để làm chúng dương, phải tính lại những góc và offset liên quan.

Riêng đoạn {1}→{2}, d₂ = 0 và a₂ > 0 nên O₂ − O₁ = a₂ x₂: trục x₂ trùng đường thẳng O₁O₂, hướng từ O₁ qua O₂. Mũi tên được đặt tại O₂ và kéo dài ra ngoài. Đây là hệ quả của cách chọn gốc trong bảng này; với một cặp hệ DH có dᵢ khác zero, đường nối hai gốc không nhất thiết trùng xᵢ.

## Gốc và hướng trục ở cấu hình q = 0

Tất cả vị trí và hướng trong bảng sau biểu diễn theo base:

| Hệ | O (mm) | Hướng x | Hướng z |
|---|---|---|---|
| {0} | (0, 0, 0) | (1, 0, 0) | (0, 0, 1) |
| {1} | (0, 0, 328) | (1, 0, 0) | (0, 1, 0) |
| {2} | (50, 0, 728) | (50/L, 0, 400/L) | (0, −1, 0) |
| {3} | (0, 0, 728) | (1, 0, 0) | (0, 0, 1) |
| {4} | (0, 0, 1128) | (1, 0, 0) | (0, −1, 0) |
| {5} | (0, 136, 1128) | (1, 0, 0) | (0, 0, 1) |
| {6} | (0, 136, 1231,5) | (1, 0, 0) | (0, 0, 1) |

Đáng chú ý, O₃ không phải gốc URDF của J4. Nó nằm trên phần kéo dài của trục J4, thấp hơn tâm J4 một đoạn 400 mm ở cấu hình zero. Dịch gốc dọc trục không làm thay đổi trục quay vật lý. O₄ nằm tại giao điểm trục J4 và J5; vị trí gốc hệ không được mặc định bằng tâm khớp cùng chỉ số.

Ở các tư thế khác, các hệ quay và dịch theo robot; không giữ các mũi tên x/z cố định trong world.

## Kiểm chứng

Đã kiểm tra cấu hình zero, tư thế gập và 200 cấu hình ngẫu nhiên trong giới hạn URDF, tổng cộng 202 cấu hình:

- Nhân A₁…A₆ và so sánh vị trí/hướng flange với tích biến đổi URDF.
- Kiểm tra mỗi zᵢ₋₁ cùng chiều và cùng đường thẳng với trục vật lý Jᵢ.
- Kiểm tra xᵢ vuông góc zᵢ₋₁ và quan hệ tịnh tiến \(O_i-O_{i-1}=d_i z_{i-1}+a_i x_i\).

Sai khác vị trí flange lớn nhất 4,78e-16 m; sai khác phần tử ma trận quay lớn nhất 8,88e-16. Tất cả kiểm tra đạt. Đây là kiểm chứng chuyển quy ước trên mô hình URDF, không phải đo kiểm robot thật.

Tệp [sr5_standard_dh.json](/home/anhquoc2910/Documents/ChatGPT/Weldcom/sr5_project_report/results/sr5_standard_dh.json) lưu bảng chính xác, kết quả kiểm tra và ma trận các hệ ở hai tư thế. Tệp [CSV](/home/anhquoc2910/Documents/ChatGPT/Weldcom/sr5_project_report/results/sr5_standard_dh.csv) dùng m/rad, cột cuối là offset θᵢ−qᵢ.

Tái tạo hình và kiểm tra:

```bash
cd /home/anhquoc2910/Documents/ChatGPT/Weldcom
/usr/bin/python3 sr5_project_report/draw_standard_dh.py
```
