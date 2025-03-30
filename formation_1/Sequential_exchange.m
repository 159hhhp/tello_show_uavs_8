function velocities = Sequential_exchange(current_positions,i)
% 功能：每个飞机移动到下个飞机所在位置

% 设置默认位置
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

    % 定义控制器参数
    Kp = 1.5;% 定义仿真参数

% 目标位置
target_positions = circshift(target_positions,i);

% 计算误差
error = target_positions - current_positions;
             
% 计算控制量       
velocities = Kp * error; 
end
