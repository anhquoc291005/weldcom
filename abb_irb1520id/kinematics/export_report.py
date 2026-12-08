"""Create the Vietnamese calculation report using reportlab and verified outputs.

Requires reportlab (available in the Codex bundled document Python runtime).
"""
from pathlib import Path
import json
from xml.sax.saxutils import escape
from reportlab.pdfgen import canvas
from reportlab.platypus import SimpleDocTemplate, Paragraph, Spacer, Image, Table, TableStyle, PageBreak, Preformatted
from reportlab.lib.styles import getSampleStyleSheet, ParagraphStyle
from reportlab.lib import colors
from reportlab.lib.enums import TA_CENTER
from reportlab.pdfbase import pdfmetrics
from reportlab.pdfbase.ttfonts import TTFont

ROOT = Path(__file__).resolve().parents[1]
RESULTS = ROOT/'results/kinematics'
OUTPUT = ROOT/'output/pdf'
FONT = Path('/usr/share/fonts/truetype/dejavu')


def main():
    validation = json.loads((RESULTS/'validation.json').read_text())
    examples = json.loads((RESULTS/'examples.json').read_text())
    physics = json.loads((ROOT/'results/tracking_summary.json').read_text())
    planning = json.loads((ROOT/'results/summary.json').read_text())
    assert validation['passed'] and physics['passed'] and planning['success']
    OUTPUT.mkdir(parents=True, exist_ok=True)
    for name, file in [('DV', 'DejaVuSans.ttf'), ('DV-B', 'DejaVuSans-Bold.ttf'), ('Mono', 'DejaVuSansMono.ttf')]:
        pdfmetrics.registerFont(TTFont(name, str(FONT/file)))
    pdfmetrics.registerFontFamily('DV', normal='DV', bold='DV-B', italic='DV', boldItalic='DV-B')
    styles = getSampleStyleSheet()
    styles.add(ParagraphStyle('BodyVN', fontName='DV', fontSize=9.5, leading=14.4, spaceAfter=8, textColor=colors.HexColor('#263749')))
    styles.add(ParagraphStyle('TitleVN', fontName='DV-B', fontSize=23, leading=30, spaceAfter=16, textColor=colors.HexColor('#102f49')))
    styles.add(ParagraphStyle('HeadingVN', fontName='DV-B', fontSize=16, leading=22, spaceAfter=14, textColor=colors.HexColor('#126c8d')))
    styles.add(ParagraphStyle('SmallVN', parent=styles['BodyVN'], fontSize=8, leading=11))
    styles.add(ParagraphStyle('MonoVN', fontName='Mono', fontSize=8.1, leading=12, spaceAfter=10))
    story = []

    def p(text, style='BodyVN'):
        story.append(Paragraph(text, styles[style]))

    def heading(text):
        p(text, 'HeadingVN')

    def code(text):
        story.append(Preformatted(text, styles['MonoVN']))

    def pic(name, width=480):
        path = RESULTS/name
        from reportlab.lib.utils import ImageReader
        w, h = ImageReader(str(path)).getSize()
        story.append(Image(str(path), width=width, height=width*h/w))
        story.append(Spacer(1, 8))

    def table(rows, widths=None):
        data = [[Paragraph(escape(str(x)), styles['SmallVN']) for x in row] for row in rows]
        t = Table(data, colWidths=widths, repeatRows=1, hAlign='LEFT')
        t.setStyle(TableStyle([
            ('BACKGROUND', (0, 0), (-1, 0), colors.HexColor('#dbeaf2')),
            ('ROWBACKGROUNDS', (0, 1), (-1, -1), [colors.white, colors.HexColor('#f3f6f8')]),
            ('VALIGN', (0, 0), (-1, -1), 'TOP'), ('BOTTOMPADDING', (0, 0), (-1, -1), 7),
            ('TOPPADDING', (0, 0), (-1, -1), 7),
            ('LINEBELOW', (0, 0), (-1, 0), .7, colors.HexColor('#7ea9bb'))]))
        story.append(t); story.append(Spacer(1, 12))

    def page():
        story.append(PageBreak())

    p('ABB IRB 1520ID<br/>Động học thuận, động học ngược<br/>và mô phỏng đường hàn', 'TitleVN')
    p('Triển khai theo quy trình ROKAE SR5 • Kiểm tra ngày 08/12/2026', 'HeadingVN')
    p('Đã đọc cả <b>weldcom</b> và <b>Weldcom_2026</b>. Bản triển khai chính nằm trong '
      '<b>weldcom/abb_irb1520id</b>. Báo cáo dùng kết quả tính lại, không chỉ trích số liệu cũ.')
    pic('simulation_preview.png')
    table([['Hạng mục', 'Kết quả'],
           ['Động học thuận', 'Tích biến đổi URDF, bảng D-H tiêu chuẩn và Jacobian độc lập'],
           ['Động học ngược', 'Bán giải tích: 1 ẩn q6 + Brent; bộ giải số SVD có damping'],
           ['Đối chiếu', f"{validation['configurations']} cấu hình; {validation['path']['points']} pose đường V"],
           ['Mô phỏng vật lý', f"MuJoCo {physics['mujoco_version']}; {physics['physics_steps']:,} bước, Δt = 2 ms"]], [115, 365])
    p('<b>Phạm vi:</b> hình học từ URDF cộng đồng đã khóa phiên bản. Mỏ dài 180 mm là giả định. '
      'Khối lượng, quán tính và giới hạn mômen dùng cho mô phỏng chưa được ABB xác nhận. '
      'Sai số tính toán/mô phỏng không phải độ chính xác của robot thật.', 'SmallVN')

    page(); heading('1. Nguồn hình học và quy ước')
    p('Robot ABB IRB 1520ID-4/1.5 có 6 trục, tải danh định 4 kg và tầm với 1,5 m theo ABB [1]. '
      'Các con số dùng để lập mô hình bên dưới lấy trực tiếp từ URDF [2], không suy từ tầm với danh định.')
    table([['Khớp', 'Tịnh tiến từ frame cha (mm)', 'Trục dương', 'Khoảng góc URDF (rad)'],
           [1, '0; 0; 179', '+Z', '−2,967 … 2,967'],
           [2, '160; −101; 274', '−Y', '−1,571 … 2,618'],
           [3, '0; −20; 590', '−Y', '−1,745 … 1,396'],
           [4, '217; 121,676; 200', '−X', '−2,705 … 2,705'],
           [5, '506; 51,824; 0', '−Y', '−2,356 … 2,356'],
           [6, '189,629; −52,5; 0', '+X', '−3,491 … 3,491']], [40, 205, 65, 170])
    p('Góc q là góc URDF, dùng radian trong mã. Tất cả origin quay của 6 khớp là 0. '
      'Hệ world trùng base. Mặt bích có phép quay cố định Ry(1,57); TCP cách mặt bích 0,18 m theo +Z của mặt bích.')
    code('T_link6,TCP = Ry(1.57) Tz(0.18)\nT_base,TCP = T_base,link6 T_link6,TCP')
    p('Giữ nguyên <b>1,57 rad</b> thay vì π/2. Chênh lệch 0,04563° làm dịch TCP khoảng 0,14334 mm '
      'với mỏ 180 mm nếu tự làm tròn. Quy ước này bảo đảm FK/IK khớp đúng mô hình đang mô phỏng.')
    p('Độ lệch cổ tay hiệu dụng ε = 121,676 − 101 − 20 = <b>0,676 mm</b>; đồng thời '
      '51,824 − 52,5 = −0,676 mm. Vì vậy mô hình cộng đồng này không được tự coi là cổ tay cầu hoàn hảo. '
      'Đây là đặc điểm URDF hiện có, chưa kết luận là kích thước hiệu chuẩn của robot thật.')
    pic('dh_frames.png')

    page(); heading('2. Bảng D-H tiêu chuẩn và động học thuận')
    p('Chọn z(i−1) trùng trục dương khớp i. Frame 0 trùng base; frame 6 D-H cần phép đổi hệ cố định tới link_6. '
      'Bảng sau là một cách gán hợp lệ, đã kiểm tra cả hướng trục và vị trí đường trục.')
    table([['i', 'aᵢ (mm)', 'dᵢ (mm)', 'αᵢ (độ)', 'θᵢ'],
           [1, 160, 453, 90, 'q₁'], [2, 590, 0, 0, 'q₂ + 90°'],
           [3, 200, '−0,676', '−90', 'q₃'], [4, 0, '−723', 90, 'q₄'],
           [5, 0, '0,676', 90, 'q₅'], [6, 0, '189,629', 0, 'q₆']], [35, 105, 110, 100, 130])
    code('A_i = Rz(θ_i) Tz(d_i) Tx(a_i) Rx(α_i)\n\n      [ cθ  −sθ cα   sθ sα   a cθ ]\nA_i = [ sθ   cθ cα  −cθ sα   a sθ ]\n      [  0     sα      cα      d   ]\n      [  0      0       0      1   ]\n\nC = T_DH6,link6 = [ 0  0  1  0 ]\n                 [ 0 −1  0  0 ]\n                 [ 1  0  0  0 ]\n                 [ 0  0  0  1 ]\n\nT_base,flange = A1 A2 A3 A4 A5 A6 C Ry(1.57)\nT_base,TCP    = T_base,flange Tz(0.18)')
    p('Trong ma trận tính toán, a và d phải đổi sang mét. d₄ âm vì trục dương khớp 4 là −X. '
      'Các origin D-H nằm trên đường trục khớp; chúng không bắt buộc trùng origin của link URDF.')
    p('<b>Kiểm tra cấu hình q = 0:</b> mặt bích có p = (1,072629; 0; 1,243) m, '
      'R = Ry(1,57). TCP thu được:')
    zero = examples['zero_tcp']
    code('\n'.join('[ '+' '.join(f'{x: .9f}' for x in row)+' ]' for row in zero))
    p('Có thể tính bằng tích biến đổi gốc: Bᵢ(qᵢ) = Trans(oᵢ) Rot(uᵢ,qᵢ), '
      'T = B₁…B₆ Ry(1,57) Tz(0,18). Cách này độc lập với việc gán D-H và được dùng làm chuẩn đối chiếu.')

    page(); heading('3. Động học ngược bán giải tích như SR5')
    p('Ở SR5, bộ giải trong <b>sr5_analytic/ik_giai_tich.py</b> rút về một ẩn q₆ rồi dùng Brent. '
      'Ở ABB, áp dụng cùng ý tưởng nhưng suy lại hình học, dấu trục và phép đổi hệ. '
      'Không thay số ABB vào công thức SR5.')
    p('<b>Bước 1 - Bỏ dụng cụ và góc gá mặt bích.</b> Từ pose TCP đặt, tính pose link_6 là (R,p):')
    code('T6 = Td [Ry(1.57) Tz(0.18)]⁻¹\nR = Rz(q1) Ry(−q2−q3) Rx(−q4) Ry(−q5) Rx(q6)')
    p('<b>Bước 2 - Chọn q₆ làm ẩn quét.</b> Đặt ε = 0,000676 m, eᵧ = (0,1,0)ᵀ:')
    code('W(q6) = R Rx(−q6)\ny5(q6) = W(q6) e_y\nP(q6) = p − 0.189629 R e_x + ε y5(q6)')
    p('Từ chuỗi tịnh tiến URDF, rút gọn chính xác:')
    code('P = Rz(q1) { [0.16, ε, 0.453]ᵀ\n           + Ry(−q2) [0, 0, 0.59]ᵀ\n           + Ry(−q2−q3) [0.723, 0, 0.2]ᵀ }')
    p('<b>Bước 3 - Hai nhánh vai và hai nhánh khuỷu.</b> Nếu ρ &lt; |ε| hoặc |c| &gt; 1, '
      'bỏ nhánh không đạt hình học. Khi hợp lệ:')
    code('ρ = hypot(Px, Py); φ = atan2(Py, Px); γ = asin(ε/ρ)\nq1 = φ − γ   hoặc   φ − (π − γ)\nr = cos(q1) Px + sin(q1) Py − 0.16\nz = Pz − 0.453\nL = 0.59; M = hypot(0.723, 0.2); β = atan2(0.2,0.723)\nc = (r² + z² − L² − M²)/(2 L M); δ = ±acos(c)\nq2 = atan2(z,r) − atan2(M sinδ, L + M cosδ) − π/2\nq3 = δ − β + π/2')
    p('<b>Bước 4 - Giải một phương trình vô hướng.</b> R₀₃ = Rz(q₁)Ry(−q₂−q₃), B = R₀₃ᵀW. '
      'Điều kiện cần là f(q₆) = B₁₂ = 0 (chỉ số toán bắt đầu từ 1; mã dùng B[0,1]).')
    code('q4 = atan2(−B32, B22)\nq5 = atan2(−B13, B11)')
    p('Quét q₆ trong giới hạn URDF; giải khoảng đổi dấu bằng Brent, dò thêm cực tiểu gần 0. '
      'Tự tăng mật độ quét nếu chưa có nghiệm, tối đa 5.760 khoảng. '
      'Liệt kê các góc tương đương ±2π còn trong giới hạn, kiểm tra lại FK cả vị trí/hướng, '
      'chọn nghiệm gần cấu hình trước bằng khoảng cách góc thực, không wrap bỏ qua giới hạn.', 'SmallVN')
    p('<b>Giới hạn:</b> đây là bán giải tích (vẫn tìm nghiệm số một ẩn). Lưới quét hữu hạn không chứng minh '
      'tìm đủ mọi nghiệm, nhất là nghiệm tiếp xúc, biên vùng với và họ nghiệm kỳ dị.', 'SmallVN')

    page(); heading('4. Jacobian và IK số để đối chiếu')
    p('Với trục đơn vị uᵢ và điểm oᵢ trên trục khớp biểu diễn trong base, Jacobian tại TCP là:')
    code('J_i = [ u_i × (p_TCP − o_i) ]\n      [        u_i          ]\n[v; ω] = J(q) q̇')
    p('Ba hàng dưới biểu diễn vận tốc góc trong base; không phải đạo hàm trực tiếp của roll, pitch, yaw. '
      'Khi đổi từ flange sang TCP lệch tâm, ba hàng tuyến tính thay đổi.')
    p('Bộ giải số độc lập dùng sai số pose, SVD có damping và giảm bước. Độ dài đặc trưng 1,5 m '
      'được dùng để chuẩn hóa phần tịnh tiến trước khi đánh giá điều kiện ma trận.')
    code('e = [ pd − p ; Log(Rd Rᵀ)∨ ]\nW = diag(1/1.5, 1/1.5, 1/1.5, 1, 1, 1)\nWJ = U Σ Vᵀ\nΔq = V diag(σ/(σ²+λ²)) Uᵀ W e\nq_next = clip(q + η Δq, q_min, q_max)')
    p('Giới hạn bước lớn nhất 0,25 rad; η giảm theo lũy thừa 1/2 cho tới khi chuẩn sai số giảm. '
      'Tối đa 180 vòng; tiêu chí dừng: sai số vị trí &lt; 10⁻¹⁰ m và hướng &lt; 10⁻¹⁰ rad. '
      'Nếu không hội tụ thì trả lỗi, không nhận cấu hình sai là nghiệm. Đây là thuật toán tự triển khai để '
      'đối chiếu, không khẳng định trùng từng bước nội bộ KDL.')
    m = validation['max_errors']; v = validation['path']
    table([['Phép kiểm tra mới', 'Sai khác / kết quả'],
           ['D-H so với tích URDF (max phần tử)', f"{m['dh_matrix']:.3e}"],
           ['Đường trục D-H với URDF', f"{m['dh_axis_line_distance_m']:.3e} m"],
           ['FK độc lập với MuJoCo', f"{m['mujoco_position_m']:.3e} m"],
           ['Jacobian độc lập với MuJoCo', f"{m['mujoco_jacobian']:.3e}"],
           ['Jacobian với sai phân trung tâm', f"{m['finite_difference_jacobian']:.3e}"],
           ['IK từ FK ngẫu nhiên + biên + gần kỳ dị', f"{validation['reachable_ik_recovered']}/{validation['configurations']} pose đạt"],
           ['IK bán giải tích trên đường V', f"{v['max_semi_analytic_position_error_mm']:.3e} mm"],
           ['IK số độc lập trên đường V', f"{v['max_numeric_position_error_mm']:.3e} mm"],
           ['FK của nghiệm MoveIt/KDL', f"{v['max_kdl_position_error_mm']:.6f} mm"],
           ['Chênh góc IK bán giải tích với KDL', f"{v['max_semi_analytic_vs_kdl_deg']:.6f}°"]], [320, 160])
    p('Tập kiểm tra gồm 200 cấu hình ngẫu nhiên có seed cố định và 6 cấu hình đặc biệt. '
      'Các pose ngoài tầm với và ma trận quay không hợp lệ đều bị từ chối. Tìm được nghiệm cho pose '
      'không đồng nghĩa khôi phục duy nhất cùng bộ góc ở cấu hình kỳ dị.', 'SmallVN')

    page(); heading('5. Bài hàn chữ V và ví dụ tính số')
    p('Giữ bài hàn ABB đã có để so sánh trực tiếp với quy trình ROKAE: A = (0,78; −0,13; 0,65), '
      'B = (0,95; 0; 0,65), C = (0,78; 0,13; 0,65) m. Hướng TCP R = diag(1,−1,−1), mỏ hướng xuống. '
      'TCP ở mặt phôi danh định, clearance = 0; hình học mỏ kết thúc trước TCP 20 mm.')
    p('Mỗi nhánh dài khoảng 214,009 mm. Demo ABB dùng tiến độ bậc ba; bản SR5 V tham khảo dùng bậc năm. '
      'Giữ bậc ba của ABB hiện tại để không thay đổi bài kiểm tra đã xây dựng:')
    code('u = t/T; s(u) = 3u² − 2u³\npd = pA + s(u)(pB − pA)\nv_peak = 1.5 L/T; T = 1.5 L/0.005\nT_branch ≈ 64.203 s; T_total ≈ 128.406 s')
    p('Vận tốc bằng 0 ở A, B và C; tốc độ đỉnh 5 mm/s, không phải tốc độ hàn đều suốt nhánh. '
      'Gia tốc có thể gián đoạn ở đầu/cuối và chỗ nối. CSV được nội suy góc tuyến tính khi thực thi.')
    rows = [['Điểm', 't (s)']+[f'q{i} (°)' for i in range(1, 7)]]
    for ex in examples['ABC']:
        rows.append([ex['point'], f"{ex['time_s']:.3f}"]+[f'{x:.4f}' for x in ex['q_deg']])
    table(rows, [35, 55]+[65]*6)
    p('<b>Ví dụ tại A:</b> sau khi thay 6 góc ở hàng A vào tích D-H và phép gá mỏ:')
    code('\n'.join('[ '+' '.join(f'{x: .9f}' for x in row)+' ]' for row in examples['ABC'][0]['T_base_tcp']))
    p('Các bảng JSON/CSV giữ đầy đủ độ chính xác; bảng trên đã làm tròn. Mỗi pose đích giải từ nghiệm trước, '
      'không chỉ nội suy 3 cấu hình A–B–C. Nghiệm bán giải tích được so với cả KDL và IK số độc lập ở đủ 2.571 điểm.')
    p(f"Bước góc lớn nhất của quỹ đạo bán giải tích: {v['max_semi_analytic_step_deg']:.6f}°. "
      f"Chênh lệch lớn nhất với IK số độc lập: {v['max_semi_analytic_vs_numeric_deg']:.3e}°. "
      'Các CSV này phục vụ so sánh toán học; mô phỏng vật lý sử dụng CSV KDL đã qua kiểm tra mesh va chạm.')

    page(); heading('6. Góc, vận tốc và gia tốc khớp')
    pic('joint_angles.png', width=400)
    p('Đường KDL và bán giải tích gần như trùng nhau. Sai khác nhỏ phù hợp với dung sai dừng của KDL. '
      'Các góc theo thời gian và số vòng lặp IK được lưu riêng để có thể kiểm tra từng mẫu.')
    pic('joint_rates.png', width=400)
    p('Vận tốc và gia tốc ở đây tính bằng sai phân trên mẫu. Không suy ra gia tốc liên tục của '
      'lệnh nội suy tuyến tính; chưa kiểm tra theo giới hạn gia tốc chính hãng.', 'SmallVN')

    page(); heading('7. Mô phỏng vật lý và kiểm tra va chạm')
    p('Luồng giống ROKAE: pose TCP → MoveIt/KDL → kiểm tra giới hạn/va chạm → CSV góc '
      '→ điều khiển mômen → MuJoCo mj_step. Góc thực sinh từ tích phân động lực học, '
      'không gán qpos theo từng frame để thay cho mô phỏng.')
    code('τ = clip(Kp(qref − q) + Kd(q̇ref − q̇) + h(q,q̇), ±τmax)\nΔt = 0.002 s; g = [0, 0, −9.81] m/s²')
    pic('tcp_errors.png')
    table([['Chỉ tiêu', 'Kết quả lần chạy này'],
           ['Pose IK / mẫu nội suy kiểm tra mesh', f"{planning['points']} / {planning['dense_samples']}"],
           ['Mẫu va chạm / vượt giới hạn khi lập đường', f"{planning['dense_collision_samples']} / {planning['dense_out_of_bounds_samples']}"],
           ['Thời gian mô phỏng gồm giữ cuối', f"{physics['simulated_s']:.3f} s"],
           ['Sai số bám TCP lớn nhất / RMS', f"{physics['max_tcp_tracking_error_mm']:.6f} / {physics['rms_tcp_tracking_error_mm']:.6f} mm"],
           ['Sai số hướng lớn nhất', f"{physics['max_orientation_tracking_error_deg']:.6f}°"],
           ['Bước tiếp xúc robot / vượt giới hạn / bão hòa', f"{physics['robot_contact_steps']} / {physics['joint_limit_violation_steps']} / {physics['saturated_steps']}"],
           ['Kiểm tra trọng lực khi tắt mômen', f"Góc đổi tối đa {physics['unpowered_arm_max_joint_change_rad_after_0_2s']:.6f} rad sau 0,2 s"]], [315, 165])
    p('Đối chiếu mesh là kiểm tra lấy mẫu, không chứng minh tránh va chạm liên tục. MuJoCo dùng convex hull '
      'cho khâu, khác mesh MoveIt. Mô hình chưa có dây/ống, camera, đồ gá thật, hồ quang, nhiệt hoặc nóng chảy. '
      'GIF phát nhanh khoảng 8× từ góc đo trong tracking.csv; không phải video chạy thời gian thực.', 'SmallVN')

    page(); heading('8. Tệp bàn giao, chạy lại và nguồn')
    p('Tất cả đường dẫn dưới đây tính từ <b>/home/anhquoc2910/weldcom</b>. '
      'Các thư mục generated/ và results/ được Git bỏ qua theo cấu hình repository; '
      'mã mới ở kinematics/ và báo cáo PDF ở output/pdf/.')
    table([['Tệp / thư mục trong abb_irb1520id', 'Nội dung'],
           ['kinematics/model.py', 'FK URDF, D-H, Jacobian, IK số và bán giải tích; không cần ROS để tính một pose'],
           ['kinematics/validate.py', 'Kiểm tra độc lập và đối chiếu toàn đường; CSV/JSON/đồ thị'],
           ['kinematics/render_motion.py', 'Ảnh động từ trạng thái vật lý đã đo'],
           ['results/kinematics/validation.json', 'Số đo mới, SHA256 URDF, phạm vi kiểm chứng'],
           ['results/kinematics/examples.json', 'Ma trận FK, Jacobian và góc tại A, B, C'],
           ['results/kinematics/standard_dh.csv', 'Bảng D-H theo mét/radian quy đổi'],
           ['results/kinematics/trajectory_*.csv', 'Nghiệm IK độc lập dùng đối chiếu'],
           ['results/kinematics/abb_welding_simulation.gif', 'Mô phỏng chuyển động để xem nhanh']], [265, 215])
    code('# Tính FK và liệt kê nghiệm IK cùng pose\n.venv-ros-mujoco/bin/python \\\n  abb_irb1520id/kinematics/model.py 10 30 -60 20 -70 15 --ik\n\n# Tính lại toàn bộ, chạy vật lý, tạo đồ thị/GIF\nbash abb_irb1520id/kinematics/run.sh --replan\n\n# Cửa sổ MuJoCo tương tác\nbash abb_irb1520id/view.sh --rate 2\n\n# ROS 2 action, MuJoCo và RViz\nbash abb_irb1520id/run_ros.sh --view --rviz --rate 2 --keep-open')
    p('Phần ROS 2 kế thừa bridge đang có; lượt này chạy lại lập đường, kiểm chứng toán học và MuJoCo độc lập. '
      'Không ghi nhận một phép thử ROS 2 action mới trong số liệu của báo cáo này.')
    p('<b>[1] ABB:</b> <link href="https://www.abb.com/global/en/areas/robotics/products/robots/articulated-robots/medium-robots/irb-1520id">Trang sản phẩm IRB 1520ID</link>; '
      '<link href="https://library.e.abb.com/public/8afae80b46614d93873b9867490e3a1a/IRB%201520ID%20datasheet_20240726.pdf">datasheet 26/07/2024</link>. '
      'Dùng cho thông số danh định, không thay nguồn URDF.', 'SmallVN')
    p('<b>[2] Hình học:</b> <link href="https://github.com/work-r-labs/robots/tree/ab6aa489855256de07ba46c7b45887fdbc42b607/library/ABB/IRB1520ID_4_150_v1">work-r-labs/robots, revision ab6aa489855256de07ba46c7b45887fdbc42b607</link>. '
      'Giấy phép ở assets/LICENSE; manifest ở generated/sources.json.', 'SmallVN')
    p('<b>[3] Tham khảo cách làm SR5:</b> weldcom/rokae_sr5/forward_kinematics/fk.py; '
      'project_report/draw_standard_dh.py; simulation/mujoco/simulate.py; '
      'Weldcom_2026/sr5_analytic/ik_giai_tich.py. Các công thức ABB được suy lại và kiểm chứng riêng.', 'SmallVN')

    def footer(c, doc):
        c.setFont('DV', 8); c.setFillColor(colors.HexColor('#6b7e8a'))
        c.drawString(42, 25, 'WELDCOM | ABB IRB 1520ID | Hình học cộng đồng, động lực học ước lượng')
        c.drawRightString(553, 25, str(doc.page))

    target = OUTPUT/'ABB_IRB1520ID_Dong_hoc_va_mo_phong.pdf'
    doc = SimpleDocTemplate(str(target), pagesize=(595.28, 841.89),
                            rightMargin=48, leftMargin=48, topMargin=42, bottomMargin=45,
                            title='ABB IRB 1520ID - Động học và mô phỏng', author='Weldcom')
    doc.build(story, onFirstPage=footer, onLaterPages=footer)
    print(target)


if __name__ == '__main__':
    main()
