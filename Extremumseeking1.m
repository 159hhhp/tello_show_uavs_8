close all; clear all;
clc

%参数选择 ω=1.3  α= 5  q_x=1.6 c_x=0.125 s∈[0,0.6466]
Det = 0.05;
N   = 100/Det;

% 正确数据
w   = 1.2;
a   = 3;
qx  = 1.5;
cx  = 0.125; 
qy  = 1.3;
cy  = 0.115; 
xref = 20;
yref = 20;

%对照组数据
% w    = 30;
% a    = 0.08;
% qx   = 1;
% cx   = 10; 
% qy   = 0.5;
% cy   = 10; 
% xref = 20;
% yref = 20;


x     = 0;
y     = 0;
zx     = [0; 0];
zy     = [0; 0];
vx    = 0;
vy    = 0;
vxr   = 0;
vyr   = 0;
zetax = 0;
zetay = 0;
Jx    = 0;
Jy    = 0;
Cx     = [-0.06706, -1.234]; 
Cy     = [1.446,    0.2322];
%数据储存空间
x_res        = zeros(1, N);
y_res        = zeros(1, N);
zx_res       = zeros(2, N);
zy_res       = zeros(2, N);
vx_res       = zeros(1, N);
vy_res       = zeros(1, N);
vxr_res      = zeros(1, N);
vyr_res      = zeros(1, N);
dvxr_res     = zeros(1, N);
dvyr_res     = zeros(1, N);
zetaoutx_res = zeros(1, N);
zetaouty_res = zeros(1, N);
Jx_res       = zeros(1, N);
Jy_res       = zeros(1, N);
t            = zeros(1, N);
referencex   = ones(1, N)*xref;
referencey   = ones(1, N)*yref;
referdvxr    = zeros(1, N);
for idx = 1: N
    
    %ω=1.3    α= 5  q_x=1.6 c_x=0.125 s∈[0,0.6466]
    % J = f^* - q_x |x - x^*|^2    f^* = 10  x^* = 20
    
    t(1, idx) = idx*Det;
    
    Jx = 10 - qx*(x - xref + 0*sin(Det*idx))^2;
    Jy = 10 - qy*(y - yref + 0*sin(Det*idx))^2;
    
    zetax = rungekutta(@modelfilter, zetax, Jx, Det);
    zetay = rungekutta(@modelfilter, zetay, Jy, Det);
    %滤波器输出信号
    zetaoutx = - zetax + Jx;
    zetaouty = - zetay + Jy;
    
    vxr = zetaoutx*sin(w*Det*idx)*cx + a*w*cos(w*Det*idx);
    vyr = -zetaouty*cos(w*Det*idx)*cy + a*w*sin(w*Det*idx);
    
    zx = rungekutta(@modeltrackingx, zx, vxr, Det);
    zy = rungekutta(@modeltrackingy, zy, vyr, Det);
    
    zx = phi_sat(zx);
    zy = phi_sat(zy);
    %速度跟踪输出信号
    vx = Cx*zx;
    vy = Cy*zy;
    
    x = rungekutta(@model, x, vx, Det);
    y = rungekutta(@model, y, vy, Det);
    
    %记录变量
    x_res(1, idx)       = x;
    y_res(1, idx)       = y;
    zx_res(:, idx)       = zx;
    zy_res(:, idx)       = zy;
    Jx_res(1, idx)       = Jx;
    Jy_res(1, idx)       = Jy;
    zetaoutx_res(1, idx) = zetaoutx;
    zetaouty_res(1, idx) = zetaouty;
    vxr_res(1, idx)     = vxr;
    vx_res(1, idx)     = vx;
    vyr_res(1, idx)     = vyr;
    vy_res(1, idx)     = vy;
end

n = phi_sat(-20)

dvxr = diff(vxr_res)./Det;
dvyr = diff(vyr_res)./Det;

time = [0.2:0.1:100];

%计算自相关函数
autocorr_data = xcorr(dvxr);

%寻找自相关函数的峰值并用于周期长度
[~, peaks] = findpeaks(autocorr_data);
estimated_period_length = median(diff(peaks));
%分割数据为多个周期
num_periods = floor(length(dvxr) / estimated_period_length);
periods = reshape(dvxr(1:num_periods*estimated_period_length), estimated_period_length, num_periods);
%计算周期均值
period_means = mean(periods, 1);

figure(12);
plot(period_means);
xlabel('周期编号');
ylabel('平均值');
title('未知周期性数据的平均值图像');


% figure(8)
% hold on; grid on;
% plot(time(1, :), dvxr(1, :), 'b', 'LineWidth', 1.5);
% plot(time(1, :), dvyr(1, :), 'r', 'LineWidth', 1.5);
% plot(time(1, :), dvyr(1, :), 'r', 'LineWidth', 1.5);

% figure(6)
% hold on; grid on;
% plot(t(1,:), referencex(1, :), 'b', 'LineWidth', 1.5);
% plot(t(1,:), x_res(1, :), 'r', 'LineWidth', 1.5);
% plot(t(1,:), x_resCopy(1, :), 'g', 'LineWidth', 1.5);
% plot(t(1,:), x_resCopyCopy(1, :), 'b', 'LineWidth', 1.5);
% plot(t(1,:), x_resCopyCopyCopy(1, :), 'c', 'LineWidth', 1.5);
% plot(t(1,:), x_resCopyCopyCopyCopyCopy(1, :), 'm', 'LineWidth', 1.5);
% plot(t(1,:), x_resCopyCopyCopyCopy(1, :), 'y', 'LineWidth', 1.5);
% xlabel('Time(sec)');
% ylabel('Position(m)')
% legend('Reference position','a = 0.5','a = 1','a = 1.5','a = 2','a = 3','a = 4','Location','North')
% title('The position in the x-axis direction with different parameter a');

% figure(7)
% hold on; grid on;
% plot(t(1,:), referencex(1, :), 'b', 'LineWidth', 1.5);
% plot(t(1,:), y_res(1, :), 'r', 'LineWidth', 1.5);
% plot(t(1,:), y_resCopy(1, :), 'g', 'LineWidth', 1.5);
% plot(t(1,:), y_resCopyCopy(1, :), 'b', 'LineWidth', 1.5);
% plot(t(1,:), y_resCopyCopyCopy(1, :), 'c', 'LineWidth', 1.5);
% plot(t(1,:), y_resCopyCopyCopyCopy(1, :), 'y', 'LineWidth', 1.5);
% xlabel('Time(sec)');
% ylabel('Position(m)')
% legend('Reference position','\omega = 0.5','\omega = 1','\omega = 1.5','\omega = 2','\omega = 2.5','Location','North')
% title('The position in the y-axis direction with different parameter \omega');

figure(1)
subplot(2,1,1)
hold on; grid on;
plot(t(1,:), x_res(1, :), 'r', 'LineWidth', 1.5);
plot(t(1,:), referencex(1, :), 'b', 'LineWidth', 1.5);
xlabel('Time(sec)');
ylabel('Position(m)')
%legend('Position of the agent','Desired position')
title('The position in the x-axis direction');
axis equal;
subplot(2,1,2)
hold on; grid on;
plot(t(1,:), y_res(1, :), 'r', 'LineWidth', 1.5);
plot(t(1,:), referencey(1, :), 'b', 'LineWidth', 1.5);
xlabel('Time(s)');
ylabel('Position(m)')
title('The position in the y-axis direction');
axis([0 100 -30 35]);

figure(2)
subplot(2,1,1); hold on;
plot(t(1,:), vx_res(1, :), 'r-+', 'LineWidth', 1.5,'MarkerIndices',1:2:length(vx_res));
plot(t(1,:), vxr_res(1, :), 'b--o', 'LineWidth', 1.5,'MarkerIndices',1:100:length(vxr_res));
legend('Real control input','Reference control input');
xlabel('Time(sec)');
ylabel('Velocity(m/s)')
title('Control input in the x-axis direction');
grid on;
%axis([0 100 -20 20]); 
subplot(2,1,2);hold on;
plot(t(1,:), vy_res(1, :), 'r-+', 'LineWidth', 1.5,'MarkerIndices',1:2:length(vy_res));
plot(t(1,:), vyr_res(1, :), 'b--o', 'LineWidth', 1.5,'MarkerIndices',1:100:length(vyr_res));
legend('Position of the agent','Desired position');
xlabel('Time(sec)');
ylabel('Velocity(m/s)')
title('Control input in the y-axis direction');
grid on;
%axis([0 100 -20 20]); 
% figure(3)
% plot(t(1,:), Jx_res(1, :), 'r');
% xlabel('Time(sec)');
% ylabel('J = f(x)')
% %title('Velocity along the x-axis');

figure(4); hold on; grid on;
plot(x_res(1,:), y_res(1, :), 'r', 'LineWidth', 1.5);
plot(20, 20,'o','MarkerFaceColor', 'b');
legend('State trajectory of the agent','Desired position')
xlabel('Position(m)');
ylabel('Position(m)')
axis equal; grid on; box on;
title('State trajectory of the quad-rotor aircraft');
%axis([-5 30 0 25]);

figure(5)
hold on; grid on;
subplot(2,1,1);
plot(t(1,:), Jx_res(1, :), 'g--');
xlabel('Time(sec)');
ylabel('J(m/s)')
subplot(2,1,2);
plot(t(1,:), Jy_res(1, :), 'g--');
xlabel('Time(sec)');
ylabel('J(m/s)')

function x = rungekutta(fun, x0, u, h)
k1 = fun(x0       , u);
k2 = fun(x0+h/2*k1, u);
k3 = fun(x0+h/2*k2, u);
k4 = fun(x0+  h*k3, u);
x = x0 + h/6*(k1 + 2*k2 + 2*k3 + k4);
end


function dx = model(~, u)
dx = u;
end

function dzeta = modelfilter(zeta, j)
dzeta = -zeta + j;
end

function dz = modeltrackingx(z, vr)
dz = [-0.8918*z(1)-1.234*z(2) + vr; z(1)];
end

function dz = modeltrackingy(z, vr)
dz = [-1.29*z(1)-0.2622*z(2) + vr; 0.125*z(1)];
end

function y = phi_sat(x)
 k = 1;
 y = k*x;
 y = min(max(y, -10), 10);
end

function y = psi_sat(x)
 k = 1;
 y = k*x;
 y = min(max(y, -10), 10);
end

