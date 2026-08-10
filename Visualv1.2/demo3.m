% 清理遗留的句柄
close all; clear all; clc;

% 定义无人机数量
numDrones = 8;

% 创建drawfunction对象
draw = drawfunction;

% 初始化参数
dt = 0.02;              % 时间步长
safeDistance = 3.5;     % 增加安全距离
maxSpeed = 2.8;         % 提升最大速度
arrivalThreshold = 0.2; % 适当放宽到达阈值

% 初始化无人机状态（结构体数组）
drones = struct('position', [], 'velocity', [], 'target', []);
theta = linspace(0, 2*pi, numDrones+1); theta(end) = [];
targetPositions = 18 * [cos(theta); sin(theta)];  % 扩大目标圆半径

% 改进的初始位置生成（在四个象限分散）
rng(1);
quadrantPos = @() [randi([-20,-5]), randi([5,20])];
initialPositions = zeros(2,numDrones);
for i = 1:numDrones
    q = quadrantPos();
    initialPositions(:,i) = [q(randi(2)); q(randi(2))] + randn(2,1)*3;
end

% 分配初始状态
for i = 1:numDrones
    drones(i).position = initialPositions(:,i);
    drones(i).velocity = [0; 0];
    drones(i).target = targetPositions(:,i);
end

% 创建可视化窗口
h = draw.initializeDronesFigure([drones.position]);
axis([-22 22 -22 22]);  % 扩大坐标系范围

% 主循环
while true
    startTime = tic;
    
    % 检查到达状态
    activeDrones = sum(arrayfun(@(d) norm(d.position-d.target), drones) > arrivalThreshold);
    if activeDrones == 0
        disp('All drones arrived!');
        break; 
    end
    
    % 更新状态
    newPositions = zeros(2, numDrones);
    for i = 1:numDrones
        % 增强型速度控制
        targetDir = drones(i).target - drones(i).position;
        distToTarget = norm(targetDir);
        
        % 自适应速度调节
        adaptiveSpeed = min(maxSpeed, 0.6*distToTarget);
        targetVel = (targetDir/norm(targetDir)) * adaptiveSpeed;
        
        % 改进的避障算法
        avoidanceVel = [0;0];
        for j = 1:numDrones
            if i == j, continue; end
            deltaPos = drones(i).position - drones(j).position;
            dist = norm(deltaPos);
            if dist < safeDistance
                avoidanceWeight = 1.2 * (safeDistance - dist)/safeDistance;
                avoidanceVel = avoidanceVel + avoidanceWeight*deltaPos/(dist^2+0.1);
            end
        end
        
        % 速度合成与限制
        desiredVel = targetVel + avoidanceVel;
        speed = norm(desiredVel);
        if speed > maxSpeed
            desiredVel = desiredVel/speed * maxSpeed;
        end
        
        % 动态速度平滑（根据距离调整平滑度）
        smoothFactor = 0.85 - 0.1*(distToTarget/18);
        drones(i).velocity = smoothFactor*drones(i).velocity + (1-smoothFactor)*desiredVel;
        
        % 更新位置
        newPositions(:,i) = drones(i).position + drones(i).velocity*dt;
    end
    
    % 统一更新位置
    for i = 1:numDrones
        drones(i).position = newPositions(:,i);
    end
    
    % 更新可视化
    h = draw.updateDronesPosition(h, [drones.position], [drones.velocity], 4);
    
    % 精确控制循环频率
    elapsed = toc(startTime);
    pause(max(dt - elapsed, 0));
end