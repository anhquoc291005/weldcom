# CHƯƠNG 2. ĐỘNG HỌC ROBOT ROKAE SR5-5/0.9C

## 2.1. Cấu tạo

![Mô hình robot SR5 và kích thước hình học](/home/anhquoc2910/Documents/ChatGPT/Weldcom/sr5_mujoco/results/sr5_kinematic_dimensions_bent.png)

*Hình 2.1. Mô hình robot ROKAE xMateSR5 và các kích thước hình học theo URDF.*

Robot ROKAE SR5-5/0.9C thuộc dòng robot cộng tác xMate SR, có cấu trúc động học nối tiếp gồm sáu khớp quay, ký hiệu 6R. Trong mô hình động học, robot được biểu diễn bởi một khâu đế cố định và sáu khâu chuyển động nối với nhau bằng các khớp quay. Mặt bích ở khâu cuối dùng để lắp dụng cụ công tác; trong phạm vi đề tài, dụng cụ có thể là mỏ hàn hoặc camera quan sát vùng hàn. [1], [2]

Cấu tạo robot được mô tả như sau:

- **Khâu đế cố định L0:** liên kết robot với bệ lắp đặt và làm cơ sở xác định hệ tọa độ gốc.
- **Khớp J1 và khâu L1:** tạo chuyển động quay phần thân quanh trục thứ nhất.
- **Khớp J2 và khâu L2:** tạo chuyển động tại vai, mang cánh tay trên.
- **Khớp J3 và khâu L3:** tạo chuyển động tại khuỷu, mang phần cẳng tay.
- **Các khớp J4, J5, J6 cùng các khâu L4, L5, L6:** tạo thành cụm cổ tay và mặt bích lắp dụng cụ.
- **Sáu khớp quay chủ động:** được mô tả bằng sáu biến góc khớp; vị trí và hướng dụng cụ phụ thuộc phối hợp chuyển động của toàn bộ chuỗi khớp. [2]

Vector biến khớp được ký hiệu:

\[
\mathbf q=[q_1,q_2,q_3,q_4,q_5,q_6]^T.
\]

Tư thế dụng cụ trong không gian công tác được biểu diễn bởi vị trí \(\mathbf p=[x,y,z]^T\) và ma trận quay \(R\), hoặc ma trận biến đổi thuần nhất:

\[
T_{base,TCP}=\begin{bmatrix}R&\mathbf p\\0&1\end{bmatrix}.
\]

Khi xây dựng bài toán động học, cần khai báo riêng phép biến đổi từ mặt bích robot đến TCP mỏ hàn hoặc tâm quang học camera. Các kích thước gá dụng cụ là đầu vào của mô hình và không được đồng nhất với kích thước robot do hãng công bố.

### Thông số kỹ thuật cơ bản

| Thông số | Giá trị công bố cho SR5-5/0.9C |
|---|---:|
| Số trục | 6 |
| Tải trọng tối đa | 5 kg |
| Tầm với tối đa | 919 mm |
| Khối lượng robot | Khoảng 16,5 kg |
| Độ lặp lại vị trí | ±0,03 mm |
| Tốc độ tối đa mỗi khớp | 180°/s |
| Tốc độ tối đa đầu công tác | ≤ 2 m/s |
| Cấp bảo vệ | IP54 |

Nguồn: bảng thông số xMate SR của ROKAE, cột SR5-5/0.9C. Độ lặp lại vị trí là chỉ tiêu riêng, không đồng nghĩa sai số bám đường thực tế hoặc dung sai của bộ giải IK. [1]

### Các kích thước hình học dùng trong mô phỏng

Đề tài sử dụng hình học xMateSR5 từ mô hình ROS 2 công khai của ROKAE. Các thành phần dịch chuyển giữa gốc các khâu theo hệ tọa độ cục bộ của URDF gồm: [2]

| Liên kết | Dịch chuyển theo hệ cha (x, y, z), mm |
|---|---|
| Đế → L1 | (0; 0; 328) |
| L1 → L2 | (0; 0; 0) |
| L2 → L3 | (50; 0; 400) |
| L3 → L4 | (−50; 0; 400) |
| L4 → L5 | (0; 136; 0) |
| L5 → L6 | (0; 0; 103,5) |

Hai giá trị 400 mm là các thành phần tịnh tiến dọc trục cục bộ. Vì có độ lệch ngang 50 mm, khoảng cách giữa hai gốc tương ứng là \(\sqrt{400^2+50^2}\approx403,113\) mm. Bảng trên mô tả hình học URDF, không phải bảng DH; khi lập bảng DH phải gán lại hệ trục và xác định các offset góc tương ứng.

Giới hạn góc khớp cần chọn theo đúng biến thể phần cứng. Manual phân biệt bản BxxxAxC với WxxxBxC: J1/J4/J5/J6 có giới hạn lần lượt là ±175° hoặc ±360°; J2 từ −160° đến +150°, J3 từ −170° đến +140°. Mô hình URDF hiện dùng phạm vi xấp xỉ bản ±360° ở J1/J4/J5/J6. [3]

### Nguồn tham khảo

[1] ROKAE, [xMate SR Series Datasheet](https://static.rokae.com/Downloads/DataSheet/ROKAE_xMate%20SR_EN.pdf), bảng SR5-5/0.9C.

[2] ROKAE, [mô hình xMateSR5 trong rokae_ros2](https://github.com/RokaeRobot/rokae_ros2/blob/d6a508c38513d4c39b2f10f14275d0e26df7fb43/rokae_description/urdf/xMateSR5.urdf.xacro), bản được sử dụng trong mô phỏng. Hình trong mục này dựng từ mesh và URDF, không phải bản vẽ kích thước do hãng phát hành.

[3] ROKAE, [SR5-5/0.9C Hardware Installation Manual](https://static.rokae.com/Downloads/Manual/SR5-5%200.9C%20Hardware%20Installation%20Manual.pdf), bảng thông số tại trang in 23–24.
