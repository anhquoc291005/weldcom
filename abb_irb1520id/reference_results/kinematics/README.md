# Kết quả ABB IRB 1520ID (chạy lại ngày 11/12/2026)

Bản lưu của lần chạy MoveIt/KDL theo quy ước trục của ABB (J2+ đổ ra trước, J3+/J5+ gập xuống; J5 từ -90° đến +135°), đối chiếu FK/IK độc lập và MuJoCo 3.12.0.
Xem [hướng dẫn chính](../../README.md) và [báo cáo PDF](../../output/pdf/ABB_IRB1520ID_Dong_hoc_va_mo_phong.pdf).

| Tệp | Nội dung |
|---|---|
| `validation.json` | Kiểm chứng 206 cấu hình và 2.571 pose đường V; SHA256 URDF |
| `examples.json`, `standard_dh.csv` | Ví dụ A–B–C và bảng D–H |
| `ik_comparison.csv` | Sai số ba bộ giải theo thời gian |
| `trajectory_semi_analytic.csv`, `trajectory_numeric.csv` | Nghiệm hai bộ giải độc lập để đối chiếu toán học |
| `kdl_trajectory.csv`, `planning_summary.json` | Quỹ đạo KDL được kiểm tra mesh, kết quả lập đường |
| `measured_tracking.csv`, `tracking_summary.json` | Góc/vận tốc/mômen/TCP đo từ mô phỏng và thống kê |
| `trajectory_checks.json` | Kiểm tra giới hạn góc/vận tốc; thống kê gia tốc |
| `sources.json` | Nguồn, phiên bản, giả thiết và SHA256 tài nguyên |
| `*.png`, `abb_welding_simulation.gif` | Đồ thị và ảnh động từ trạng thái đo |
| `animation_metadata.json` | Thông tin cách dựng ảnh động |
| `checksums.json` | SHA256 từng tệp của bản kết quả này |

Các kết quả ROS 2 action ở thư mục cha thuộc lần thử trước; chúng không nằm trong
phép kiểm chứng này và vẫn theo quy ước trục cũ (-Y/-X cho J2–J5). Chạy lại bằng `bash abb_irb1520id/kinematics/run.sh --replan`
từ gốc repository sẽ tạo dữ liệu mới ở `generated/` và `results/`.
