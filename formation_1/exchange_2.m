function velocities = exchange_2(current_positions,i)

% 函数需要两个参数，当前位置和第i-1次交换
% 功能：每次调用该函数，1号飞机与i号飞机交换位置

num_planes = 5;

% 定义控制器参数
Kp = 0.5;% 定义仿真参数


% 设定飞机初始位置（等距分布在圆周上）
initial_positions = zeros(num_planes, 2);

radius = 1; % 圆形轨迹半径
center = [0, 0]; % 圆心坐标
theta = linspace(0, 2*pi, num_planes+1); % 计算每个飞机的角度
theta = theta(1:end-1); % 去掉最后一个角度，避免重复
initial_positions(:, 1) = center(1) + radius * cos(theta); % X 坐标
initial_positions(:, 2) = center(2) + radius * sin(theta); % Y 坐标
initial_positions(:, 3) = [1.5;1.5;1.5;1.5;1.5];

target_positions = initial_positions;

% 目标位置
for j=1:i
        positions = target_positions;
        target_positions(1,:) = positions(j,:);
        target_positions(j,:) = positions(1,:);
end

% 计算误差
error = target_positions - current_positions;
             
% 计算控制量       
velocities = Kp * error; 
end
