# Inverted Pendulum – LQR & Energy Swing-up (MATLAB/Simulink)

Mô phỏng và thiết kế bộ điều khiển cho hệ con lắc ngược (inverted pendulum) trên xe trượt (cart), dùng chiến lược **energy-based swing-up** (đưa con lắc từ vị trí treo thẳng đứng lên vị trí cân bằng không ổn định bằng cách bơm/rút năng lượng) kết hợp **LQR** (Linear-Quadratic Regulator – bộ điều khiển tối ưu tuyến tính-toàn phương) để giữ thăng bằng quanh điểm cân bằng, và bộ lọc **Kalman** (Kalman filter – bộ ước lượng trạng thái tối ưu từ tín hiệu đo có nhiễu) để ước lượng các trạng thái không đo trực tiếp được.

## Cấu trúc repo

| File | Nội dung |
|---|---|
| `jacobi.m` | Tuyến tính hóa (linearization) mô hình phi tuyến quanh điểm cân bằng bằng ma trận Jacobi (symbolic, dùng `jacobian()`), với **lực F** làm biến điều khiển. Tính ma trận A, B; thiết kế `K` bằng `lqr()` và gain Kalman liên tục `Lkalman` bằng `lqe()`. |
| `jacobiforacce.m` | Tương tự `jacobi.m` nhưng dùng **gia tốc a** làm biến điều khiển thay vì lực. Có thêm bước **rời rạc hóa** (discretization, `c2d()`) sang thời gian rời rạc với `Ts = 0.005s`, đổi thứ tự trạng thái sang `[theta, theta', x, x']` bằng ma trận hoán vị `T`, rồi xuất các ma trận `K`, `Ad`, `Bd`, `Cd`, `Ld` — đây là các hệ số dùng để nạp vào vi điều khiển (ví dụ STM32) chạy bộ điều khiển rời rạc trên phần cứng thật. |
| `byVinhLQR.slx` | Mô hình Simulink triển khai bộ điều khiển LQR (và swing-up bằng energy) cho hệ con lắc-xe trượt. |
| `bymyselfLQG.slx` | Mô hình Simulink mở rộng thành **LQG** (LQR + Kalman filter) — dùng bộ lọc Kalman để ước lượng trạng thái từ cảm biến trước khi đưa vào bộ điều khiển LQR. |

## Mô hình vật lý

Hệ gồm xe trượt khối lượng `M` mang con lắc khối lượng `m`, chiều dài đến trọng tâm `l`, mô-men quán tính `I`. Các thông số mặc định trong script (đơn vị SI):
I = 0.0007176 % mô-men quán tính con lắc
l = 0.15 % khoảng cách tâm khối con lắc
m = 0.174 % khối lượng con lắc
M = 0.4104 % khối lượng xe trượt
b = 0.00003 % hệ số ma sát nhớt tại trục quay
c = 1.5 % hệ số ma sát của xe trượt
g = 9.81


Trạng thái: `x1 = x` (vị trí xe), `x2 = theta` (góc con lắc), `x3 = x'`, `x4 = theta'`. Điểm cân bằng tuyến tính hóa là `theta = pi` (con lắc hướng lên).

## Cách chạy

1. Mở MATLAB, chạy `jacobi.m` (điều khiển bằng lực) hoặc `jacobiforacce.m` (điều khiển bằng gia tốc, có rời rạc hóa) — script cần **Symbolic Math Toolbox** (cho `jacobian`, `subs`, `simplify`) và **Control System Toolbox** (cho `lqr`, `lqe`, `c2d`, `dlqe`, `ssdata`).
2. Script in ra các ma trận `K`, `Ad`, `Bd`, `Cd`, `Ld` cần thiết.
3. Mở `byVinhLQR.slx` hoặc `bymyselfLQG.slx` trong Simulink, nạp các giá trị `K`/gain Kalman vừa tính vào workspace rồi chạy mô phỏng.
4. Với `jacobiforacce.m`: các ma trận rời rạc `Ad, Bd, Cd, Ld2` cùng `K` (đã sắp theo thứ tự `theta, theta', x, x'`) là đầu ra cuối để nạp trực tiếp vào firmware vi điều khiển.
