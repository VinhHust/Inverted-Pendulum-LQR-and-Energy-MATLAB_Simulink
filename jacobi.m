

clc;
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





syms M1 m1 l1 I1 g1 b1 c1 F1 x1 x2 x3 x4 %khai bao cac bien toan hoc, thay vi coi la cac gia tri dai so thi la cac bien so
x1eq = 0; x2eq = pi; x3eq = 0; x4eq = 0; Feq = 0; %vi tri can bang dung de linearized 
%x1 = x, x2 = theta, x3=x', x4 = theta'

alpha = M1*m1*l1^2 + (M1+m1)*I1 + m1^2*l1^2*sin(x2)^2; 
f1 = x3;
f2 = x4;
f3 = (b1*m1*l1*x4*cos(x2) + m1^2*l1^2*g1*sin(x2)*cos(x2) + (I1+m1*l1^2)*(F1-c1*x3+m1*l1*x4*sin(x2)))/alpha;
f4 = -(F1*m1*l1*cos(x2) - c1*m1*l1*x3*cos(x2) + m1^2*l1^2*x4^2*sin(x2)*cos(x2) + (M1 + m1)*(b1*x4 + m1*g1*l1*sin(x2))) / alpha;

f = [f1,f2,f3,f4];
X= [x1,x2,x3,x4];
U = F1; %bien dieu khien 

%tim ma tran jacobi
A0 = jacobian(f,X);
B0 = jacobian(f,U); 


%thay cac gia tri tai diem can bang vao
A1 = subs(A0,[x1,x2,x3,x4,F1,],[x1eq,x2eq,x3eq,x4eq,F1]);
B1 = subs(B0,[x1,x2,x3,x4,F1],[x1eq,x2eq,x3eq,x4eq,F1]);

Ax = simplify(A1);
Bx = simplify(B1);
%ma tran A B sau khi tuyen tinh hoa la Ax va Bx 

Avalue = subs(Ax, [M1,m1,l1,I1,g1,b1,c1], [Mvalue,mvalue,lvalue,Ivalue,gvalue,bvalue,cvalue]);
Bvalue = subs(Bx, [M1,m1,l1,I1,g1,b1,c1], [Mvalue,mvalue,lvalue,Ivalue,gvalue,bvalue,cvalue]);

Afinal = double(Avalue); %ma trận A,B cuối cùng sau khi thay số và giản lược
Bfinal = double(Bvalue);


Q = diag([700,1300, 200, 200]); %ma trận phạt các thành phần trạng thái 
R = 0.04; %ma trận phạt thành phần hiệu suất
KKK = lqr(Afinal,Bfinal,Q,R); %tính hệ số K 

%Bo loc Kalman%
G = diag([1 1 1 1]); %ma trận tác động của nhiễu

Rn = [2.5e-7 0; 
       0 5.3e-8]; %ma trận hiệp biến nhiễu đo lường: mức độ tin tưởng vào cảm biến
%Rn càng bé thì càng tin tưởng vào cảm biến
C = [1 0 0 0; 
    0 1 0 0]; %y=Cx, là ma trận 2x4 vì chỉ measure được 2 tham số là vị trí và góc quay 

Qn = diag([1e-9, 1e-9, 1e-2, 1e-2]); %ma trận hiệp biến nhiễu quá trình: mức độ tin tưởng vào hệ thống, mô hình toán
%Qn càng bé thì càng tin tưởng vào dự báo từ mô hình
Lkalman = lqe(Afinal,G,C,Qn,Rn);                                                                                                        