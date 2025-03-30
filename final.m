close all; clc; clear all;
% opt=optimset('Display','off');
%% 场景边界
env_x = [-3.0;3.0];
env_y = [-3.0;3.0];
env_z = [0;3.0];
%% 随机生成障碍物 
radius_obstacles = 0.15;         
num_obstacles = 20;                        % 障碍点数量:前三个是圈 后两个是障碍物
x_obstacles = (2 + 2) * rand(1, num_obstacles) - 2;   % 生成随机坐标 坐标范围为在2 2 2
y_obstacles = (2 + 2) * rand(1, num_obstacles) - 2;
z_obstacles = 2 * rand(1, num_obstacles);
position_obstacle = [x_obstacles;y_obstacles;z_obstacles]; 
%% 基于该场景随机生成3-10个以内的运动体的位置信息:运动体之间需要有一定的位置间隔，如果小于该间隔距离则重新生成
a = 1;
distance_agent = @(p1, p2) norm(p1 - p2);                                              % 函数：计算两点之间的距离
interval_agent = 0.3;                                                                  % 点与点之间的最小间隔
num_agent      = 10;%randi([5, 10]);                                                       % 随机生成点数量5-10个
position_agent = zeros(3,num_agent);                                                  % 初始化点坐标
position_agent(:,1) = [(3 + 3) * rand() - 3, (3 + 3) * rand() - 3, 3 * rand()];       % 生成第一个点
for i = 2:num_agent                                                                    % 生成剩余点并保证距离大于0.3
    isvalid_agent = false;
    while ~isvalid_agent
        new_agent = [(3 + 3) * rand() - 3, (3 + 3) * rand() - 3, 2 * rand()]';           % 生成一个新的点坐标
        isvalid_agent = true;                                                     
        for j = 1:i-1                                                                   % 检查新点与已有点的距离
            if distance_agent(new_agent, position_agent(:,j)) < interval_agent         % 如果该点与已有点的距离不满足要求，则结束此次循环
                isvalid_agent = false;break;
            end
        end
        if ~isvalid_agent               
            continue;         % 继续while循环生成新的一个坐标
        end
        position_agent(:,i) = new_agent;
    end
end

%% 随机生成智能体目标点位
x_goal = [ -1.6 -1.2 -0.8 -0.4 0 0.4 0.8 1.2 1.6 1.8];   % 生成随机坐标 坐标范围为在2 2 2
y_goal = [3 3 3 3 3 3 3 3 3 3 ];
z_goal = [1.5 1.5 1.5 1.5 1.5 1.5 1.5 1.5 1.5 1.5 ];
position_goal = [x_goal;y_goal;z_goal]; 
%% 仿真初始化查看生成的运动体位置点
p_original = [0;0];
H = graphic_init();
Time  = 4; 
T    = 0.01;
%% 主程序入口
for i = 1:(Time/T)
    t = i*T;
    v_aim = 2.7*(position_goal - position_agent);
    %% 安全滤波器: 需要对每一个智能体执行安全控制
    AA = []; bb = [];
    for i_agent = 1:num_agent
        position_agent_to_obstacle = position_agent;
        position_agent_to_obstacle(:,i_agent)= [];           % 除去第i个智能体本身的位置
        pos_obstacles = [position_agent_to_obstacle position_obstacle];   % 障碍物有：其他智能体 障碍物后两个  (:,end-1:end)
        [As, bs, v_safe] = safety_filter(position_agent(:,i_agent),pos_obstacles, v_aim(:,i_agent));
%         v_safe = v_aim(:,i_agent);
        num_contrains = size(As,1);
        position_agent(:,i_agent) = rungekutta(@m_position, position_agent(:,i_agent), v_safe, T);          % 更新中心点的位置
        AA = [AA;As];
        bb = [bb;bs];
    end
    %% 更新图形:包括每个智能体的位置和轨迹
    set(H.plot3_agents, 'XData', position_agent(1,:), 'YData', position_agent(2,:), 'ZData', position_agent(3,:));   % 位置
    % 轨迹
    H.feasibleRegionOriginal_1 = half_space_2D(H.feasibleRegionOriginal_1,     AA((1+(1 - 1)*num_contrains):1*num_contrains, :),       bb((1+(1 - 1)*num_contrains):1*num_contrains, :), H.axes_range, 'm', 'domain', 'Original', p_original);
    H.feasibleRegionOriginal_2 = half_space_2D(H.feasibleRegionOriginal_2,     AA((1+(2 - 1)*num_contrains):2*num_contrains, :),    bb((1+(2 - 1)*num_contrains):2*num_contrains, :), H.axes_range, 'm', 'domain', 'Original', p_original);
    H.feasibleRegionOriginal_3 = half_space_2D(H.feasibleRegionOriginal_3,     AA((1+(3 - 1)*num_contrains):3*num_contrains, :),       bb((1+(3 - 1)*num_contrains):3*num_contrains, :), H.axes_range, 'm', 'domain', 'Original', p_original);
    H.feasibleRegionOriginal_4 = half_space_2D(H.feasibleRegionOriginal_4,     AA((1+(4 - 1)*num_contrains):4*num_contrains, :),       bb((1+(4 - 1)*num_contrains):4*num_contrains, :), H.axes_range, 'm', 'domain', 'Original', p_original);
    H.feasibleRegionOriginal_5 = half_space_2D(H.feasibleRegionOriginal_5,     AA((1+(5 - 1)*num_contrains):5*num_contrains, :),       bb((1+(5 - 1)*num_contrains):5*num_contrains, :), H.axes_range, 'm', 'domain', 'Original', p_original);
    H.feasibleRegionOriginal_6 = half_space_2D(H.feasibleRegionOriginal_6,     AA((1+(6 - 1)*num_contrains):6*num_contrains, :),       bb((1+(6 - 1)*num_contrains):6*num_contrains, :), H.axes_range, 'm', 'domain', 'Original', p_original);
    H.feasibleRegionOriginal_7 = half_space_2D(H.feasibleRegionOriginal_7,     AA((1+(7 - 1)*num_contrains):7*num_contrains, :),       bb((1+(7 - 1)*num_contrains):7*num_contrains, :), H.axes_range, 'm', 'domain', 'Original', p_original);
    H.feasibleRegionOriginal_8 = half_space_2D(H.feasibleRegionOriginal_8,     AA((1+(8 - 1)*num_contrains):8*num_contrains, :),       bb((1+(8 - 1)*num_contrains):8*num_contrains, :), H.axes_range, 'm', 'domain', 'Original', p_original);
    H.feasibleRegionOriginal_9 = half_space_2D(H.feasibleRegionOriginal_9,     AA((1+(9 - 1)*num_contrains):9*num_contrains, :),       bb((1+(9 - 1)*num_contrains):9*num_contrains, :), H.axes_range, 'm', 'domain', 'Original', p_original);
    H.feasibleRegionOriginal_10 = half_space_2D(H.feasibleRegionOriginal_10,   AA((1+(10 - 1)*num_contrains):10*num_contrains, :),     bb((1+(10 - 1)*num_contrains):10*num_contrains, :), H.axes_range, 'm', 'domain', 'Original', p_original);
    drawnow;
end


%% 龙格库塔求解器
function x = rungekutta(fun, x0, u, h)
% FcnHandlesUsed  = isa(fun,'function_handle');
k1 = fun(x0       , u);
k2 = fun(x0+h/2*k1, u);
k3 = fun(x0+h/2*k2, u);
k4 = fun(x0+  h*k3, u);
x = x0 + h/6*(k1 + 2*k2 + 2*k3 + k4);
end
%% 智能体一阶积分器模型
function dx = m_position(x, u)
A  = 0*[-1, 0  0; 0, -1 0;0 0 -1];
B  = [1 0 0; 0 1 0;0 0 1];
dx = A*x + B*u;
end

%% 创建一个画图函数句柄
function H = graphic_init()
%智能体、障碍物设置
num_agent = evalin('base','num_agent');
position_agent  = evalin('base','position_agent');  
position_goal   = evalin('base','position_goal');
position_obstacle = evalin('base','position_obstacle');
radius_obstacles = evalin('base','radius_obstacles');
env_x = evalin('base','env_x');
env_y = evalin('base','env_y');
env_z = evalin('base','env_z');
p_original = evalin('base','p_original');

figure(1);
% 画智能体位置
H.plot3_agents = plot3(position_agent(1,:),position_agent(2,:),position_agent(3,:),'o');hold on;
% 画目标位置
plot3(position_goal(1,:),position_goal(2,:),position_goal(3,:),'*'); 
% 画障碍物
[x_1,y_1,z_1]  = ellipsoid(position_obstacle(1,1),position_obstacle(2,1),position_obstacle(3,1),radius_obstacles,radius_obstacles,radius_obstacles);
surf(x_1,y_1,z_1); hold on;
[x_2,y_2,z_2]  = ellipsoid(position_obstacle(1,2),position_obstacle(2,2),position_obstacle(3,2),radius_obstacles,radius_obstacles,radius_obstacles);
surf(x_2,y_2,z_2); hold on;
[x_3,y_3,z_3]  = ellipsoid(position_obstacle(1,3),position_obstacle(2,3),position_obstacle(3,3),radius_obstacles,radius_obstacles,radius_obstacles);
surf(x_3,y_3,z_3); hold on;
[x_4,y_4,z_4]  = ellipsoid(position_obstacle(1,4),position_obstacle(2,4),position_obstacle(3,4),radius_obstacles,radius_obstacles,radius_obstacles);
surf(x_4,y_4,z_4); hold on;
[x_5,y_5,z_5]  = ellipsoid(position_obstacle(1,5),position_obstacle(2,5),position_obstacle(3,5),radius_obstacles,radius_obstacles,radius_obstacles);
surf(x_5,y_5,z_5); hold on;
[x_6,y_6,z_6]  = ellipsoid(position_obstacle(1,6),position_obstacle(2,6),position_obstacle(3,6),radius_obstacles,radius_obstacles,radius_obstacles);
surf(x_6,y_6,z_6); hold on;
[x_7,y_7,z_7]  = ellipsoid(position_obstacle(1,7),position_obstacle(2,7),position_obstacle(3,7),radius_obstacles,radius_obstacles,radius_obstacles);
surf(x_7,y_7,z_7); hold on;
[x_8,y_8,z_8]  = ellipsoid(position_obstacle(1,8),position_obstacle(2,8),position_obstacle(3,8),radius_obstacles,radius_obstacles,radius_obstacles);
surf(x_8,y_8,z_8); hold on;
[x_9,y_9,z_9]  = ellipsoid(position_obstacle(1,9),position_obstacle(2,9),position_obstacle(3,9),radius_obstacles,radius_obstacles,radius_obstacles);
surf(x_9,y_9,z_9); hold on;
[x_10,y_10,z_10]  = ellipsoid(position_obstacle(1,10),position_obstacle(2,10),position_obstacle(3,10),radius_obstacles,radius_obstacles,radius_obstacles);
surf(x_10,y_10,z_10); hold on;
[x_11,y_11,z_11]  = ellipsoid(position_obstacle(1,11),position_obstacle(2,11),position_obstacle(3,11),radius_obstacles,radius_obstacles,radius_obstacles);
surf(x_11,y_11,z_11); hold on;
[x_12,y_12,z_12]  = ellipsoid(position_obstacle(1,12),position_obstacle(2,12),position_obstacle(3,12),radius_obstacles,radius_obstacles,radius_obstacles);
surf(x_12,y_12,z_12); hold on;
[x_13,y_13,z_13]  = ellipsoid(position_obstacle(1,13),position_obstacle(2,13),position_obstacle(3,13),radius_obstacles,radius_obstacles,radius_obstacles);
surf(x_13,y_13,z_13); hold on;
[x_14,y_14,z_14]  = ellipsoid(position_obstacle(1,14),position_obstacle(2,14),position_obstacle(3,14),radius_obstacles,radius_obstacles,radius_obstacles);
surf(x_14,y_14,z_14); hold on;
[x_15,y_15,z_15]  = ellipsoid(position_obstacle(1,15),position_obstacle(2,15),position_obstacle(3,15),radius_obstacles,radius_obstacles,radius_obstacles);
surf(x_15,y_15,z_15); hold on;
[x_16,y_16,z_16]  = ellipsoid(position_obstacle(1,16),position_obstacle(2,16),position_obstacle(3,16),radius_obstacles,radius_obstacles,radius_obstacles);
surf(x_16,y_16,z_16); hold on;
[x_17,y_17,z_17]  = ellipsoid(position_obstacle(1,17),position_obstacle(2,17),position_obstacle(3,17),radius_obstacles,radius_obstacles,radius_obstacles);
surf(x_17,y_17,z_17); hold on;
[x_18,y_18,z_18]  = ellipsoid(position_obstacle(1,18),position_obstacle(2,18),position_obstacle(3,18),radius_obstacles,radius_obstacles,radius_obstacles);
surf(x_18,y_18,z_18); hold on;
[x_19,y_19,z_19]  = ellipsoid(position_obstacle(1,19),position_obstacle(2,19),position_obstacle(3,19),radius_obstacles,radius_obstacles,radius_obstacles);
surf(x_19,y_19,z_19); hold on;
[x_20,y_20,z_20]  = ellipsoid(position_obstacle(1,20),position_obstacle(2,20),position_obstacle(3,20),radius_obstacles,radius_obstacles,radius_obstacles);
surf(x_20,y_20,z_20); hold on;
H.traj     = animatedline('marker', 'none', 'markersize', 5, 'linestyle', '-', 'color', 'r', 'HandleVisibility', 'off');
%坐标轴设置
xlabel('x(t)');ylabel('y(t)');zlabel('z(t)');
axis([env_x(1) env_x(2) env_y(1) env_y(2) env_z(1) env_z(2)]);
title('多智能体安全控制');

% 画可行集合-二维
H.axes_range = [env_x(1) env_x(2) env_y(1) env_y(2)]*1.01;

figure(2);hold on;
subplot(num_agent, 2, 1)
H.feasibleRegionOriginal_1 = half_space_2D([], [0, 0], 0, H.axes_range, 'c', 'domain', '', p_original);
subplot(num_agent, 2, 2)
H.feasibleRegionOriginal_2 = half_space_2D([], [0, 0], 0, H.axes_range, 'c', 'domain', '', p_original);
subplot(num_agent, 2, 3)
H.feasibleRegionOriginal_3 = half_space_2D([], [0, 0], 0, H.axes_range, 'c', 'domain', '', p_original);
subplot(num_agent, 2, 4)
H.feasibleRegionOriginal_4 = half_space_2D([], [0, 0], 0, H.axes_range, 'c', 'domain', '', p_original);
subplot(num_agent, 2, 5)
H.feasibleRegionOriginal_5 = half_space_2D([], [0, 0], 0, H.axes_range, 'c', 'domain', '', p_original);
subplot(num_agent, 2, 6)
H.feasibleRegionOriginal_6 = half_space_2D([], [0, 0], 0, H.axes_range, 'c', 'domain', '', p_original);
subplot(num_agent, 2, 7)
H.feasibleRegionOriginal_7 = half_space_2D([], [0, 0], 0, H.axes_range, 'c', 'domain', '', p_original);
subplot(num_agent, 2, 8)
H.feasibleRegionOriginal_8 = half_space_2D([], [0, 0], 0, H.axes_range, 'c', 'domain', '', p_original);
subplot(num_agent, 2, 9)
H.feasibleRegionOriginal_9 = half_space_2D([], [0, 0], 0, H.axes_range, 'c', 'domain', '', p_original);
subplot(num_agent, 2, 10)
H.feasibleRegionOriginal_10 = half_space_2D([], [0, 0], 0, H.axes_range, 'c', 'domain', '', p_original);
%坐标轴设置
xlabel('x(t)');ylabel('y(t)');zlabel('z(t)');
axis([env_x(1) env_x(2) env_y(1) env_y(2) env_z(1) env_z(2)]);
title('可行集');
end

