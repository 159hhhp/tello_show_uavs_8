% 清理遗留的句柄
close all; clear all; clc;

% 定义无人机的数量
numDrones = 8;

% 初始化无人机的位置矩阵（每列是一个无人机的坐标）
% 第一组无人机位于场景顶部，排成一排
positions_top = [linspace(-10, 8, numDrones/2); ones(1, numDrones/2) * 10];
% 第二组无人机位于场景底部，排成一排
positions_bottom = [linspace(-8, 10, numDrones/2); ones(1, numDrones/2) * (-10)];
% 合并两组无人机位置
positions = [positions_top, positions_bottom];

% 初始化无人机的速度矩阵（每列是一个无人机的速度矢量）
% 顶部无人机向下飞行
velocities_top = [zeros(1, numDrones/2); -0.3 * ones(1, numDrones/2)];
% 底部无人机向上飞行
velocities_bottom = [zeros(1, numDrones/2); 0.3 * ones(1, numDrones/2)];
% 合并两组无人机速度
velocities = [velocities_top, velocities_bottom];

% 创建drawfunction对象
draw = drawfunction;

% 调用函数创建图形窗口
h = draw.initializeDronesFigure(positions);

% 模拟无人机的移动路径
while true
    start = tic;
    % 更新无人机的位置
    positions = positions + velocities;
    
    % 调用更新函数并接收新句柄
    h = draw.updateDronesPosition(h, positions, velocities, 4);
    time = toc(start);
    disp(time);
    pause(0.02);
end
