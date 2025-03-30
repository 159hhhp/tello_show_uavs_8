function velocities = row_rotation2(current_positions,t)
% 功能：功能1排成排，功能2开始绕原点的飞机旋转
% 定义控制器参数
Kp = 2;
timestep = 0.1; % 时间步长
circle_time = t; % 旋转一圈时间
num_steps = circle_time/timestep;% 步长数

% 提前写好每个飞机旋转的半径便于后续使用
r =[0,1.5,0.75,0.75,1.5];

num_planes = 5;
center = [0, 0]; % 圆心坐标

for i = 1:num_planes
    if i ~= 1 % 跳过中间的飞机
        
         % 计算当前飞机的角度
        current_angle = atan2(current_positions(i,2) - center(2), current_positions(i, 1) - center(1));
        
        % 计算目标角度
        target_angle = current_angle + (2*pi/num_steps);
        
        % 计算目标位置
        target_position_x = center(1) + r(i) * cos(target_angle);
        target_position_y = center(2) + r(i) * sin(target_angle);
        target_position_z = 1.5;
        % 计算误差
        error_x = target_position_x - current_positions(i, 1);
        error_y = target_position_y - current_positions(i, 2);
        error_z = target_position_z - current_positions(i, 3);
        
        % 计算控制量
        u_x = Kp * error_x;
        u_y = Kp * error_y;
        u_z = Kp * error_z;
        % 更新速度
        velocities(i,1) = u_x;
        velocities(i,2) = u_y;
        velocities(i,3) = u_z; 
    end
end
end


