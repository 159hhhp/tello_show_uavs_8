


%{
                ********************************智能单体安全滤波器******************************
                依次传入以下数据：
                1、position_self：智能体自己的位置--列向量表示
                2、pos_obstacles：障碍物位置--数组，每一个障碍物位置是一列。注：改障碍物仅是可以堪称球形的障碍物
                3、u_aim：智能单体的标称控制指令--列向量表示

%}
function [u_safe] = decentralized_safety_filter(agent_index, pos_all, u_aim, safe_distance)
    opt           = optimset('Display','off');
%     safe_distance = 0.10;                              % 安全裕度
    radius        = 0.15;                              % 运动体
%     obstacle_radius = 0.15;
    
    % 边界的安全约束
    A_boundry = [-1 0 ;1 0 ;0 -1 ;0 1 ;];      % 行向量
    h_boundry = [3-pos_all(1,agent_index);3+pos_all(1,agent_index); 3-pos_all(2,agent_index);3 + pos_all(2,agent_index)];  % 列向量
    
    % 运动体的安全约束
    position_copy                = pos_all;   
    position_copy(:,agent_index) = [];                                % 除去运动体本身的位置  就是障碍物了
    pos_obstacles                = position_copy;                     % 障碍物位置
    A_s = (pos_all(:,agent_index) - pos_obstacles)';                  % 行向量
    h_s = vecnorm(A_s')';                                             % 列向量
    A_s = A_s./h_s;
    
    % 中心点加上虚拟圆柱形障碍物--测试穿越效果是否更好的尝试
    A_center_point = [pos_all(1,agent_index), pos_all(2,agent_index)];   %  行向量
    b_center_point = norm(A_center_point) + 0.07;               % 仅是一个常数
    A_center_point = A_center_point/b_center_point;      % 
    % 最终约束矩阵
%     if clash_flag
%         A = [A_s;A_boundry;A_center_point];
%         h = [h_s;h_boundry;b_center_point];
%     else
%         
%     end
    A = [-A_s; -A_boundry];
    h = [h_s;h_boundry];   % 没有减去安全裕度的障碍函数
%     alpha = 0.7;
    for i = 1:length(h)
        if(h(i)-safe_distance-radius > 0)
            b(i,1) = 3.0*(h(i)-safe_distance-radius*2);    % h(x) = h-D
        else
            b(i,1) = 0.5*(h(i)-safe_distance-radius*2);    % h(x) = h-D
        end
    end
    
    [u_safe, fval, exitflag, output, lambda] =  quadprog(eye(2), -u_aim, A, b/2, [],[],[],[],[],opt); 
    if(exitflag == -2)
        fprintf('QP-%d is infeasible.\n', agent_index);
        u_safe = zeros(2,1);
    end
end


