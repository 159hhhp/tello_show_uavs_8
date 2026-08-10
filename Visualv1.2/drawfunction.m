function draw = drawfunction
    draw.initializeDronesFigure = @initializeDronesFigure;
    draw.updateDronesPosition = @updateDronesPosition;
end

function h = initializeDronesFigure(positions)
    % 创建图形窗口
%     figure;
    figure('Position', [100, 100, 600, 600]);
    axis equal;
    xlim([-20 20]);
    ylim([-20 20]);
%     title('无人机任务可视化');
    hold on;
    % 获取当前坐标轴对象
    ax = gca;
    % 隐藏坐标轴刻度
    ax.XColor = 'none'; % 使X轴线透明
    ax.YColor = 'none'; % 使Y轴线透明
    ax.XTick = [];
    ax.YTick = [];
    
    % 初始化无人机图形对象
    numDrones = size(positions, 2);
    colors = lines(numDrones);
    
   % 重新定义三角形顶点（形心在原点，顶点朝右）
    baseSize = 0.7;
    tipOffset = baseSize;      % 顶点到形心的距离
    baseHeight = 0.5;          % 底边到形心的垂直距离
    
    % 三角形顶点坐标（形心在原点）
    baseShape = [
        tipOffset,   -tipOffset,   -tipOffset;   % X坐标
        0,           baseHeight,   -baseHeight   % Y坐标
    ];
    
    h.drones = gobjects(1, numDrones);
    h.arrows = gobjects(1, numDrones);
    h.alerts = struct();
    
    for i = 1:numDrones
        % 绘制方向三角形
        angle = atan2(0, 1); % 初始角度
        rotatedShape = rotateShape(baseShape, angle);
        h.drones(i) = fill(positions(1,i) + rotatedShape(1,:),...
                          positions(2,i) + rotatedShape(2,:),...
                          colors(i,:), 'EdgeColor', 'none');
        
        % 保留速度箭头
        h.arrows(i) = quiver(positions(1,i), positions(2,i), 0, 0,...
                            'b', 'AutoScale', 'off', 'MaxHeadSize', 1);
    end
end

function h = updateDronesPosition(h, positions, velocities, alertThreshold)
    numDrones = size(positions, 2);
    
    % 强制清除所有报警圆弧
    if isfield(h, 'alerts') && ~isempty(fieldnames(h.alerts))
        alertFields = fieldnames(h.alerts);
        for i = 1:length(alertFields)
            delete(h.alerts.(alertFields{i}));
        end
    end
    h.alerts = struct(); % 重置报警字段
    
  % 更新无人机图形
    baseSize = 0.7;
    tipOffset = baseSize;
    baseHeight = 0.5;
    baseShape = [
        tipOffset,   -tipOffset,   -tipOffset;
        0,           baseHeight,   -baseHeight
    ];
    
    for i = 1:numDrones
        % 计算旋转角度（根据速度方向）
        angle = atan2(velocities(2,i), velocities(1,i));
        
        % 旋转三角形
        rotatedShape = rotateShape(baseShape, angle);
        
        % 更新无人机位置和方向
        set(h.drones(i), 'XData', positions(1,i) + rotatedShape(1,:),...
                        'YData', positions(2,i) + rotatedShape(2,:));
        % 限制速度箭头长度
        if( norm(velocities(:,i))< 1.2)
            velocities(:,i) = 1.2*velocities(:,i)/norm(velocities(:,i));
        end
        if( norm(velocities(:,i)) > 2.2)
            velocities(:,i) = 2.2*velocities(:,i)/norm(velocities(:,i));
        end
        % 更新速度箭头
        set(h.arrows(i), 'XData', positions(1,i), 'YData', positions(2,i),...
                        'UData', velocities(1,i), 'VData', velocities(2,i));
    end
    
    % 处理报警圆弧
    safeDistance = 3.04;%安全距离，也是报警圆弧达最红的距离 !
    for i = 1:numDrones
        for j = i+1:numDrones
            distance = norm(positions(1:2,i) - positions(1:2,j));
            if distance <= alertThreshold
                % =====计算颜色渐变（绿->黄->红） =====
                 ratio = (alertThreshold - distance) / (alertThreshold - safeDistance);
                ratio = max(0, min(ratio, 1)); % 限制在[0,1]区间
                color = [ratio, 1-ratio, 0];   % RGB颜色向量
                % ===== 绘制i指向j的圆弧 =====
                vec_ij = positions(:,j) - positions(:,i);
                angle_i = atan2(vec_ij(2), vec_ij(1));
                radius = 1;
                [xc_i, yc_i] = createArc(positions(1,i), positions(2,i),...
                    radius, angle_i - pi/4, angle_i + pi/4);
                 arcHandle_i = plot(xc_i, yc_i, 'Color', color, 'LineWidth', 2);
                
                % ===== 绘制j指向i的圆弧 =====
                vec_ji = positions(:,i) - positions(:,j);
                angle_j = atan2(vec_ji(2), vec_ji(1));
                [xc_j, yc_j] = createArc(positions(1,j), positions(2,j),...
                    radius, angle_j - pi/4, angle_j + pi/4);
                arcHandle_j = plot(xc_j, yc_j, 'Color', color, 'LineWidth', 2);
                
                % 存储报警圆弧句柄
                arcName = sprintf('arc%d_%d', i, j);
                h.alerts.(arcName) = [arcHandle_i, arcHandle_j];
            end
        end
    end
    drawnow;
%     drawnow limitrate;  % 使用快速刷新模式
end

function [xc, yc] = createArc(xCenter, yCenter, radius, theta1, theta2)
    theta = linspace(theta1, theta2, 30);
    xc = xCenter + radius * cos(theta);
    yc = yCenter + radius * sin(theta);
end



function rotatedShape = rotateShape(shape, angle)
    % 旋转矩阵
    R = [cos(angle), -sin(angle);
         sin(angle),  cos(angle)];
    % 应用旋转
    rotatedShape = R * shape;
end

