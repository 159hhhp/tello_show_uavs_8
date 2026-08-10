clear all;
clc;
close all;

numplanes = 10;

% 设置圆形轨迹参数
radius = 10; % 圆形轨迹半径
center = [0, 0]; % 圆心坐标

% 初始化飞机位置和速度（等距分布在圆周上）
initial_positions = zeros(2, numplanes);
initial_velocities = ones(2, numplanes);

theta = linspace(0, 2*pi, numplanes+1); % 计算每个飞机的角度
theta = theta(1:end-1); % 去掉最后一个角度，避免重复
initial_positions(1, :) = center(1) + radius * cos(theta); % X 坐标
initial_positions(2, :) = center(2) + radius * sin(theta); % Y 坐标

% 定义仿真参数
timestep = 0.1; % 时间步长
simulation_time = 20; % 仿真时间
num_steps = simulation_time/timestep; % 步长数
t = 0:timestep:simulation_time; % 时间向量

% 调用函数创建图形窗口
draw = drawfunction;
h = draw.initializeDronesFigure(initial_positions);

% 定义PID控制器参数
Kp = 5;
Ki = 0.0;
Kd = 0.0;

% 初始化飞机位置和速度矩阵
positions = zeros(2, numplanes);
velocities = zeros(2, numplanes);

% 设置初始位置和速度
positions = initial_positions;
velocities = initial_velocities;

% 初始上一步误差
error_x_prev = zeros(1, numplanes);
error_y_prev = zeros(1, numplanes);

% 开始仿真
for i = 1:num_steps
    for j = 1:numplanes
        % 计算当前飞机到圆心的距离
        distance_to_center = norm([positions(1, j) - center(1), positions(2, j) - center(2)]);
        
        % 计算当前飞机的角度
        current_angle = atan2(positions(2,j) - center(2), positions(1, j) - center(1));
        
        % 计算目标角度
        target_angle = current_angle + (2*pi/num_steps);
        
        % 计算目标位置
        desired_position_x = center(1) + radius * cos(target_angle);
        desired_position_y = center(2) + radius * sin(target_angle);
        
        % 计算误差
        error_x = desired_position_x - positions(1, j);
        error_y = desired_position_y - positions(2, j);
        
        % 计算PID控制量
        u_x = Kp * error_x + Ki * sum(error_x) * timestep + Kd * (error_x - error_x_prev(j)) / timestep;
        u_y = Kp * error_y + Ki * sum(error_y) * timestep + Kd * (error_y - error_y_prev(j)) / timestep;
        
        % 更新上一步的误差
        error_x_prev(j) = error_x;
        error_y_prev(j) = error_y;
        
        % 更新速度
        velocities(1,j) = u_x;
        velocities(2,j) = u_y;
        
        % 更新位置
        positions(1, j) = positions(1, j) + u_x * timestep;
        positions(2, j) = positions(2, j) + u_y * timestep;                
    end
    
    % 更新图形
   h = draw.updateDronesPosition(h, positions, velocities, 5);
end