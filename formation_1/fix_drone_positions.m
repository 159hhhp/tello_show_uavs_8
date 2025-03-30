function velocities = fix_drone_positions(current_positions)
% 复位函数，输入当前位置，输出速度和偏差
% 调用函数可使飞机运动到设定好的初始位置（五边形队列）


    num_planes = 5;
    radius = 1; % 圆形轨迹半径
    center = [0, 0]; % 圆心坐标
    
    % 等距分布在圆周上
    target_positions = zeros(num_planes, 2);

    theta = linspace(0, 2*pi, num_planes+1); % 计算每个飞机的角度
    theta = theta(1:end-1); % 去掉最后一个角度，避免重复
    target_positions(:, 1) = center(1) + radius * cos(theta); % X 坐标
    target_positions(:, 2) = center(2) + radius * sin(theta); % Y 坐标
    target_positions(:, 3) = [1.5;1.5;1.5;1.5;1.5];
    
    % 设置PID控制器参数
    Kp = 1.5;

       
    % 计算误差
    error = target_positions-current_positions;
             
    % 计算控制量       
    velocities = Kp*error;   
end
