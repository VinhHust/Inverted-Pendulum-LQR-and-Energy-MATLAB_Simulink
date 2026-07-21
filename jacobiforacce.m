% Tham so dung cho mo hinh simscape 
I = 0.0007176; % Moment of inertia of Pendulum
l = 0.15; % COM of Pendulum
g = 9.81; % Gravity Constant
b= 0.00003; % viscous damping at pivot of Pendulum
c = 1.5; % friction coefficient of cart
m = 0.174; % mass of pendulum
M = 0.4104; % Mass of the cart
Er = 2*m*g*l;  % Potential Energy of Pendulum
theta_bandau = 170*pi/180;
n= 10;
wn=60;
zeta=0.707;

rvalue = 0.006; % Radius of the motor shaft
Ivalue = 0.0007176; % Moment of inertia of Pendulum
lvalue = 0.15; % COM of Pendulum
gvalue = 9.81; % Gravity Constant
bvalue = 0.00003; % viscous damping at pivot of Pendulum
cvalue = 1.5; % friction coefficient of cart
mvalue = 0.174; % mass of pendulum
Mvalue = 0.4104; % Mass of the cart

syms M1 m1 l1 I1 g1 b1 c1 a1 x1 x2 x3 x4 %khai bao cac bien toan hoc, thay vi coi la cac gia tri dai so thi la cac bien so
x1eq = 0; x2eq = pi; x3eq = 0; x4eq = 0; aeq = 0; %vi tri can bang dung de linearized 
%x1 = x, x2 = theta, x3=x', x4 = theta'

alpha = I1+ m1*l1^2; 
f1 = x3;
f2 = x4;
f3 = a1;
f4 = (-m1*g1*l1*sin(x2) - b1*x4 - m1*l1*a1*cos(x2)) / alpha;

f = [f1,f2,f3,f4];
X= [x1,x2,x3,x4];
U = a1; %bien dieu khien 

%tim ma tran jacobi
A0 = jacobian(f,X);
B0 = jacobian(f,U); 


%thay cac gia tri tai diem can bang vao
A1 = subs(A0,[x1,x2,x3,x4,a1,],[x1eq,x2eq,x3eq,x4eq,aeq]);
B1 = subs(B0,[x1,x2,x3,x4,a1],[x1eq,x2eq,x3eq,x4eq,aeq]);

Ax = simplify(A1);
Bx = simplify(B1);
%ma tran A B sau khi tuyen tinh hoa la Ax va Bx 

Avalue = subs(Ax, [M1,m1,l1,I1,g1,b1,c1], [Mvalue,mvalue,lvalue,Ivalue,gvalue,bvalue,cvalue]);
Bvalue = subs(Bx, [M1,m1,l1,I1,g1,b1,c1], [Mvalue,mvalue,lvalue,Ivalue,gvalue,bvalue,cvalue]);

Afinal = double(Avalue); %ma trận A,B cuối cùng sau khi thay số và giản lược
Bfinal = double(Bvalue);

%Bo loc Kalman%
G = diag([1 1 1 1]); %ma trận tác động của nhiễu

Rn = [2.5e-7 0; 
       0 5.3e-8]; %ma trận hiệp biến nhiễu đo lường: mức độ tin tưởng vào cảm biến
%Rn càng bé thì càng tin tưởng vào cảm biến
C = [1 0 0 0; 
    0 1 0 0]; %y=Cx, là ma trận 2x4 vì chỉ measure được 2 tham số là vị trí và góc quay 

Qn = diag([1e-4, 1e-4, 1e-2, 1e-2]); %ma trận hiệp biến nhiễu quá trình: mức độ tin tưởng vào hệ thống, mô hình toán
%Qn càng bé thì càng tin tưởng vào dự báo từ mô hình

Lkalman = lqe(Afinal,G,C,Qn,Rn);   



        %RỜI RẠC HÓA MA TRẬN 
sys_c1 = ss(Afinal, G, C, 0);
Ts = 0.005; %thời gian lấy mẫu 
sys_d1 = c2d(sys_c1,Ts);

%lấy các giá trị bên trong sys_d (state space sau khi rời rạc hóa)
[Ad, Gd, Cd, ~] = ssdata(sys_d1); 

Ld1  = dlqe(Ad,Gd,Cd,Qn,Rn);

sys_c2 = ss(Afinal, Bfinal, C, 0);
sys_d2 = c2d(sys_c2,Ts);
%lấy các giá trị bên trong sys_d (state space sau khi rời rạc hóa)
[Ad, Bd, Cd, Dd] = ssdata(sys_d2); 

    %NHIỆM VỤ : SỬA LẠI THEO ĐÚNG THỨ TỰ DÙNG ĐỂ NẠP VÀO ARRAY LQR_TUNE TRONG
    %STM32 là theta,theta', x,x'
T = [0 1 0 0;
     0 0 0 1;
     1 0 0 0;
     0 0 1 0];

A2 = T * Afinal * T';
B2 = T * Bfinal;

Q2 = diag([1300, 200, 700, 200]);   % [theta, theta_dot, x, x_dot]
R = 0.04; %ma trận phạt thành phần hiệu suất
KKK = lqr(A2, B2, Q2, R);

C2 = [1 0 0 0;
      0 0 1 0];

Rn2 = [5.3e-8  0;
       0       2.5e-7];  % [nhieu_goc, nhieu_vitri]

Qn2 = diag([1e-4, 1e-2, 1e-4, 1e-2]);  % vi du: [theta, theta_dot, x, x_dot]

sys_c1 = ss(A2, G, C2, 0);          
sys_d1 = c2d(sys_c1, Ts);
[Add, Gdd, Cdd, ~] = ssdata(sys_d1);
Ld2 = dlqe(Add, Gdd, Cdd, Qn2, Rn2);

sys_c2 = ss(A2, B2, C2, 0);
sys_d2 = c2d(sys_c2, Ts);
[~, Bdd, ~, ~] = ssdata(sys_d2);

matlab
%các ma trận dùng để nạp vào STM32 
disp('K   = '); disp(KKK)      % nap vao LQR_tune (theta,theta',x,x')
disp('Add = '); disp(Add)
disp('Bdd = '); disp(Bdd)
disp('Ld2 = '); disp(Ld2)
disp('Cdd = '); disp(Cdd)