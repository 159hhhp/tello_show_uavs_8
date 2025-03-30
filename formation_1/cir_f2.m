function velocities = cir_f2(current_positions, t)
% 五架飞机延半径为1的圆旋转，且z轴随着旋转关于z=1.5上下浮动

% 每次调用该函数，五架飞机向前旋转 0.1*2pi/t 弧度（t在调用函数时指定）
num_planes=5;

% 设置圆形轨迹参数
radius = 1; % 圆形轨迹半径
center = [0, 0]; % 圆心坐标

% 定义控制器参数
Kp = 5;

% 定义仿真参数
timestep = 0.1; % 时间步长
circle_time = t; % 一圈的时间
num_steps = circle_time/timestep; % 步长数

% 设置初始位置和速度
positions = current_positions;

for j = 1:num_planes
          
        % 计算当前飞机的角度
        current_angle = atan2(positions(j,2) - center(2), positions(j, 1) - center(1));
        
        % 计算目标角度
        target_angle = current_angle + (2*pi/num_steps);  % 根据总时长和每次移动步长来的
        
        % 计算目标位置
        target_position_x = center(1) + radius * cos(target_angle);
        target_position_y = center(2) + radius * sin(target_angle);
        target_position_z = 1.5+0.75 * sin(current_angle);
        % 计算误差
        error_x = target_position_x - positions(j, 1);
        error_y = target_position_y - positions(j, 2);
        error_z = target_position_z - positions(j, 3);
              
        % 计算控制量
        u_x = Kp * error_x;
        u_y = Kp * error_y;
        u_z = Kp * error_z;
        % 更新速度
        velocities(j,1) = u_x;
        velocities(j,2) = u_y;  
        velocities(j,3) = u_z;  
end
