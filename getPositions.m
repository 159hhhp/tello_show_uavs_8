function positions = getPositions(t)
% 定义每个运动体的路径点
points = cell(8,1);
points{1} = [0 2; 2 0; -2 -2];
points{2} = [2 -1; 0 2; 0 2];
points{3} = [-2 2; 2 -2; -2 2];
points{4} = [-2 -2; -1 2; 0 -2];
points{5} = [1 2; 1 -2; -2 0];
points{6} = [0 -2; 2 2; -2 -1];
points{7} = [2 2; -2 -1; 2 -2];
points{8} = [2 0; -2 0; 2 2];

% 设置每个运动体的速度（可根据需要调整）
speeds = [1.0, 1.5, 0.8, 1.2, 1.0, 0.7, 1.3, 0.9]; % 示例速度

positions = zeros(2,8);
for i = 1:8
    pts = points{i};
    p1 = pts(1,:);
    p2 = pts(2,:);
    p3 = pts(3,:);
    speed = speeds(i);
    
    % 计算各段距离和时间
    d1 = norm(p2 - p1);
    d2 = norm(p3 - p2);
    t1 = d1 / speed;
    t2 = d2 / speed;
    total_time = t1 + t2;
    
    % 处理零距离情况
    if total_time == 0
        pos = p3';
        positions(:,i) = pos;
        continue;
    end
    
    % 计算有效时间
    effective_t = t;
    if effective_t >= total_time
        pos = p3';
    else
        if effective_t < t1
            ratio = effective_t / t1;
            pos = p1' + (p2' - p1') * ratio;
        else
            ratio = (effective_t - t1) / t2;
            pos = p2' + (p3' - p2') * ratio;
        end
    end
    positions(:,i) = pos;
end
end