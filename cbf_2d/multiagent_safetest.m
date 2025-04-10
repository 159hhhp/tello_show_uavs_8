%{
集中式CBF测试
场景设置：圆上等间距对冲pi
%}
% 清理遗留句柄  
clear ; clc; close all;
% 控制周期
ctrl_period = 50e-3;
% 控制增益
kp_theta = 1.0;
kp = 1.0;
% 控制周期
Time  = 90; 
T    = 0.05;
%% 初始化
N = 10;                 %运动体数量
safe_distance = 0.1;    %安全裕度
%对冲目标点设置
R_circle = 2;         
theta  = linspace(0, 2*pi, N+1);
x_init      = R_circle*[sin(theta(1:N)); cos(theta(1:N))];
x_charge    = R_circle*[sin(theta(1:N)+pi+0.05); cos(theta(1:N)+pi+0.05)];
%初始化变量
car_position = x_init;
main_begin = tic; 
%% 循环开始
for i = 1:(Time/T)
t_now = toc(main_begin);
t = i*T;
% 切换控制逻辑
a = mod(t, 20);
if (a<10)
    run_state = 1;
else
    run_state = 2;
end
%% 标称控制器
if (run_state == 0)           
        car_v = zeros(2,N);
elseif (run_state == 1)
        car_v = kp * (x_charge-car_position);
elseif (run_state == 2)
        car_v = kp * (x_init-car_position);
end                
%% 安全滤波器
 u_aim    = reshape(car_v, [], 1);
 [u_safe] = centralized_safety_filter(car_position, u_aim, safe_distance);
%% 状态更新
car_position = car_position + reshape(u_safe, 2, N)* T;
%% 仿真绘图
draw(car_position,N);
end