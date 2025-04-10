function draw(positions,num_planes)
%绘图函数，输入位置进行绘图（为区分飞机已更改）

    num = num_planes;
    for j = 1:num
        plot(positions(1, j), positions(2, j), 'bo', 'MarkerSize', 15, 'MarkerFaceColor', 'b');
        hold on;
    end
% plot(positions(1, 1), positions(1, 2), 'bo', 'MarkerSize', 5, 'MarkerFaceColor', 'b');
% hold on;
% plot(positions(2, 1), positions(2, 2), 'bo', 'MarkerSize', 5, 'MarkerFaceColor', 'y');
% hold on;
% plot(positions(3, 1), positions(3, 2), 'bo', 'MarkerSize', 5, 'MarkerFaceColor', 'g');
% hold on;
% plot(positions(4, 1), positions(4, 2), 'bo', 'MarkerSize', 5, 'MarkerFaceColor', 'k');
% hold on;
% plot(positions(5, 1), positions(5, 2), 'bo', 'MarkerSize', 5, 'MarkerFaceColor', 'r');
% hold on;

radius = 1.5; % 圆形轨迹半径
center = [0, 0]; % 圆心坐标
% 绘制圆形轨迹

theta = linspace(0, 2*pi, 100);
circle_x = center(1) + radius * cos(theta);
circle_y = center(2) + radius * sin(theta);
plot(circle_x, circle_y, 'b--');

% % 绘制Z坐标水平线
% colors = {'b', 'y', 'g', 'k', 'r'};  % 飞机颜色
% z_values = positions(:, 3); % 获取Z坐标值
% for i = 1:num_planes
%    plot([-radius*1.5, radius*1.5], [z_values(i), z_values(i)], 'LineStyle', '--', 'Color', colors{i}); % 绘制水平线
% end

% 设置图形属性
axis equal;
xlim([-radius*1.5, radius*1.5]);
ylim([-radius*1.5, radius*1.5]);
xlabel('X');
ylabel('Y');
title('飞机运动仿真');
grid on;

% 暂停一小段时间，以便观察动画
pause(0.01);

% 清除上一步的绘图
clf;
end

