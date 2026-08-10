function testTrajectory()
figure(1);close(1);
hold on;
axis equal;
grid on;
xlim([-3 3]);
ylim([-3 3]);
title('运动体轨迹动态演示');
xlabel('X轴');
ylabel('Y轴');

% 创建图形对象
colors = lines(8);
h_pos = gobjects(1,8);
h_traj = gobjects(1,8);
for i = 1:8
    % 初始化轨迹
    h_traj(i) = plot(nan, nan, 'Color', colors(i,:), 'LineWidth', 1);
    % 初始化当前位置标记
    h_pos(i) = plot(nan, nan, 'o', 'Color', colors(i,:), 'MarkerFaceColor', colors(i,:));
end

% 动态更新
dt = 0.1;
for t = 0:dt:20 % 模拟20秒
    pos = trajectory(t, 1.0);
    for i = 1:8
        x = pos(1,i);
        y = pos(2,i);
        % 更新轨迹
        newX = [get(h_traj(i), 'XData'), x];
        newY = [get(h_traj(i), 'YData'), y];
        set(h_traj(i), 'XData', newX, 'YData', newY);
        % 更新标记
        set(h_pos(i), 'XData', x, 'YData', y);
    end
    drawnow;
    if (t == 0)
        pause(0.5);
    else
        pause(0.05);
    end
end
end