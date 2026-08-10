% 添加目录
addpath(genpath("optitrack_c"));
addpath("velocity_controller");
addpath("peripheral");
addpath("follow_or_surround");
addpath("cbf_2d");
addpath("Visualv1.2");

% 清理遗留的句柄
close_handles_script;
close all; clear all; clc;

% 控制周期
ctrl_period = 50e-3;

% 手柄
global cmd;
joy  = vrjoystick(1);
cmd  = gamepad2uavcmd(joy);     % the command form gamepad

% initcmd
command_port = 8889;
udp_command  = udpport("LocalPort", command_port);
cnt = 1;                                               

ip = {
    '192.168.1.111';    % 1
    '192.168.1.122';    % 2
    '192.168.1.113';    % 3
    '192.168.1.114';    % 4
    '192.168.1.115';    % 5
    '192.168.1.116';    % 6
    '192.168.1.117';    % 7
    '192.168.1.119'     % 8
}';

%% 判断所有飞机是否就绪
puanduanIP(ip);

% init states
global record_cnt;                          % 记录数据
global main_begin run_state;                % 计时
global safe_distance;
record_cnt = 0;
run_state  = 0;

%% optitrack
%   本地运行，客户端和主机端都为'127.0.0.1'
%   host ip, client ip
natnetclient = init_optitrack('192.168.1.36', '192.168.1.200');
[p, q, fTimestamp] = getdata_from_optitrack(natnetclient);

%%  创建drawfunction对象
draw = drawfunction;

% 调用函数创建图形窗口
Lager = 8;
h = draw.initializeDronesFigure(p*Lager);

%%  初始化tello飞行器
global tello_s;

for i = 1:length(ip)
    if(i == 1)
        tello_s = tello_init_struct(ip{i}, fTimestamp, ctrl_period);
    else
        tello_s(i) = tello_init_struct(ip{i}, fTimestamp, ctrl_period);
    end
    write(udp_command, uint8('command'), tello_s(i).ip, command_port);
end

safe_distance = 0.3;
tello_s = tello_update_safe_distance(tello_s, safe_distance);
tello_s = update_from_optitrack(natnetclient, 0.0, ctrl_period, tello_s);

if(size(p, 2) ~= 8) 
    error('初始化时，OptiTrack的反馈数量与设定数量不符，退出程序');
end

global t_controller;
t_controller = 0;

global t_formation formation_state;
t_formation = 0;
formation_state = 0;

global t_collision_avoidance collision_avoidance_state;
t_collision_avoidance = 0;
collision_avoidance_state = 0;

global t_tracking;
t_tracking = 0;

global p_ref;
p_ref = zeros(3, 8);

% timer
timer_handle = timer("ExecutionMode", "fixedRate", "Period", ctrl_period, ...
    "timerfcn", @(obj, event)timer_callback(obj, event, natnetclient, joy, ctrl_period));


fprintf('It is time to startup!\n');

main_begin = tic;
start(timer_handle);

while true
    t_now = toc(main_begin);

    if(t_now >= t_controller + 3.0)
        run_state = 0;
        warning('控制器出现错误，降落');
    end
    
    if(run_state == 1)
        % 起飞
        for i = 1:length(tello_s)
            write(udp_command, uint8('takeoff'), tello_s(i).ip, command_port);
        end
    elseif(run_state == 0)
        % 降落
        for i = 1:length(tello_s)
            write(udp_command, uint8('land'), tello_s(i).ip, command_port);
        end
    else
        tello_s_buffer(:, cnt) = tello_s;
        cnt = cnt + 1;

        % 正常控制
        for i = 1:length(tello_s)
            udp_command_cmd = sprintf('rc %d %d %d %d', tello_s(i).v_ctrl.roll_in, ...
                    tello_s(i).v_ctrl.pitch_in, tello_s(i).v_ctrl.throttle_in, ...
                    tello_s(i).v_ctrl.yaw_in);
            write(udp_command, uint8(udp_command_cmd), tello_s(i).ip, command_port);
        end
    end

    % 记录
    if(cmd.back == true)
        for i = 1:length(tello_s)
            write(udp_command, uint8('land'), tello_s(i).ip, command_port);
        end

        record_name = ['E', char(datetime('now', 'Format', 'yyMMdd_HHmmss')), '.mat'];
        fprintf('Write logfile ``%s'''' \n', record_name);
        save(record_name, "tello_s_buffer");
        break;
    end
    
    % 绘图
    n = length(tello_s);
    positions = zeros(3, n);
    velocities = zeros(2, n);
    for i = 1:n
        positions(:,i) = tello_s(i).info.p;
        velocities(:, i) = tello_s(i).u_safe(1:2);
    end
    h = draw.updateDronesPosition(h, positions*Lager, velocities*2, 4);
    
    % 延迟一段时间
    pause(ctrl_period - (toc(main_begin) - t_now));
end

stop(timer_handle);
delete(timer_handle);

% 关闭所有句柄
close_handles_script;

function timer_callback(obj, event, natnetclient, joy, ctrl_period)

global tello_s cmd;

global record_x record_u record_cnt u;
global main_begin run_state;

% 安全滤波相关参数
global safe_distance

% this_loop = tic;
record_cnt = record_cnt + 1;
global t_controller;

% wusi 240401
global p_ref;   % 记录轨迹点设定值;
global t_formation formation_state;
global t_collision_avoidance collision_avoidance_state min_state run_flag;
height_ref = 1.2;       % 高度
radius_ref = 0.8;       % 内圈半径
radius_ref_o = 1.6;     % 外圈半径
p_ref = zeros(3, 8);

for i_f = 1:4
    tello_s(i_f).p_ref = [radius_ref*sin(2*pi*(i_f-1)/4); radius_ref*cos(2*pi*(i_f-1)/4); height_ref];
end
for i_f = 5:8
    tello_s(i_f).p_ref = [radius_ref_o*sin(2*pi*(i_f-1)/4); radius_ref_o*cos(2*pi*(i_f-1)/4); height_ref];
end


t_now = toc(main_begin);
t_controller = t_now;


% 从OptiTrack更新反馈信息
% [p, q, fTimestamp] = getdata_from_optitrack(natnetclient);
tello_s = update_from_optitrack(natnetclient, t_now, ctrl_period, tello_s);

% 从xbox手柄读取控制命令
cmd  = gamepad2uavcmd(joy); % the command form gamepad

% control
if(cmd.start == true)
    run_state = 1; 
    tello_s = tello_reset_velocity_controller(tello_s);

    fprintf('起飞.\n');

elseif(cmd.back == true)
    run_state = 0;
    fprintf('降落.\n');

elseif(cmd.X == true && cmd.RB == true)
    run_state = 3;
    formation_state = 1;
    t_formation = t_now;
    fprintf('编队.\n');

elseif(cmd.A == true && cmd.RB == true)
    run_state = 2;
    t_collision_avoidance = t_now;
    collision_avoidance_state = 1;
    fprintf('中心对冲.\n');

elseif(cmd.Y == true && cmd.RB == true)
    run_state = 4;
    t_collision_avoidance = t_now;
    min_state = 0;
    fprintf('一字对冲.\n');

elseif(cmd.B == true && cmd.RB == true)
    run_state = 5;
    t_collision_avoidance = t_now;
    collision_avoidance_state = 0;
    fprintf('十字路口.\n');

elseif(cmd.X == true && cmd.LB == true) 
    run_state = 6;
    t_collision_avoidance = t_now;
    run_flag = 0;
    fprintf('胡乱飞行.\n');
end

if(run_state == 3)
    % 编队任务
    safe_distance = 0.40;
    tello_s = tello_update_safe_distance(tello_s, safe_distance);

    t = t_now - t_formation;
    if(formation_state == 1)
        fprintf('编队任务-定位阶段，按A进入公转阶段,%d,%f\n', formation_state, t);
        safe_distance = 0.4;
        tello_s = tello_update_safe_distance(tello_s, safe_distance);

        for i_f = 1:4
            tello_s(i_f).p_ref = [radius_ref*sin(2*pi*(i_f-1)/4); radius_ref*cos(2*pi*(i_f-1)/4); height_ref];
        end
        for i_f = 5:8
            tello_s(i_f).p_ref = [radius_ref_o*sin(2*pi*(i_f-1)/4); radius_ref_o*cos(2*pi*(i_f-1)/4); height_ref];
        end

        if(cmd.A == true && t >= 2.0)
            t_formation     = t_now;
            formation_state = 2;
        end
        if(cmd.B == true)
            formation_state = 3;
        end
    elseif(formation_state == 2)    %公转编队
        fprintf('编队任务-公转阶段，%d,%f\n', formation_state,t);
        for i_f = 1:4   % 内圈
            T = 10.0;
            tello_s(i_f).p_ref = [radius_ref*sin(2*pi*(i_f-1)/4+2*pi*t/T); radius_ref*cos(2*pi*(i_f-1)/4+2*pi*t/T); height_ref];
        end

        for i_f = 5:8  % 外圈
            T = 14.0;
            tello_s(i_f).p_ref = [radius_ref_o*sin(2*pi*(i_f-1)/4-2*pi*t/T); radius_ref_o*cos(2*pi*(i_f-1)/4-2*pi*t/T); height_ref];
        end

        if(t >= 1.8*T || cmd.B == true)
            formation_state = 3;
        end

    elseif(formation_state == 3)    % 大圆圈编队
        fprintf('编队任务-编队结束，等待进入对冲阶段,%d,%f\n', formation_state, t);

        for i_f = 5:8
            tello_s(i_f).p_ref = [radius_ref_o*sin(2*pi*(i_f-1)/4); radius_ref_o*cos(2*pi*(i_f-1)/4); height_ref];
        end

        for i_f = 1:4
            tello_s(i_f).p_ref = [radius_ref_o*sin(2*pi*(i_f-1/2)/4); radius_ref_o*cos(2*pi*(i_f-1/2)/4); height_ref];
        end

    end

elseif(run_state == 2)
    % 对冲
    safe_distance = 0.40;
    tello_s = tello_update_safe_distance(tello_s, safe_distance);

    height_ref_uav_1 = 1.45;
    radius_ref_o = 1.6;     % 外圈半径
    t = t_now - t_collision_avoidance;
    T = 4.0;
    percent = min(max(t/T, 0), 1);
    diff_angle = 0.5 * 4.8/5;
    if(collision_avoidance_state == 1)
        fprintf('中心对冲任务-开始，奇数次对冲，按下A进行反向对冲，%d\n', collision_avoidance_state);
        for i_f = 5:8
            tx0 = radius_ref_o*sin(2*pi*(i_f-1)/4);
            ty0 = radius_ref_o*cos(2*pi*(i_f-1)/4);
            tx = radius_ref_o*sin(2*pi*((i_f-1)/4 + diff_angle));
            ty = radius_ref_o*cos(2*pi*((i_f-1)/4 + diff_angle));
            diff_x = tx - tx0;
            diff_y = ty - ty0;
            tello_s(i_f).p_ref = [tx0+diff_x*percent; ty0+diff_y*percent; height_ref_uav_1];
%             p_ref(:, i_f) = [tx, ty, height_ref_uav_1];
        end

        for i_f = 1:4
            tx0 = radius_ref_o*sin(2*pi*(i_f-1/2)/4);
            ty0 = radius_ref_o*cos(2*pi*(i_f-1/2)/4);
            tx = radius_ref_o*sin(2*pi*((i_f-1/2)/4 + diff_angle));
            ty = radius_ref_o*cos(2*pi*((i_f-1/2)/4 + diff_angle));
            diff_x = tx - tx0;
            diff_y = ty - ty0;
            tello_s(i_f).p_ref = [tx0+diff_x*percent; ty0+diff_y*percent; height_ref_uav_1];
%             p_ref(:, i_f) = [tx, ty, height_ref_uav_1];
        end

        if(t >= T*1.1 && cmd.A == true)
            collision_avoidance_state = 2;
            t_collision_avoidance = t_now;
        end
    elseif(collision_avoidance_state == 2)
        fprintf('中心对冲任务-开始，偶数次对冲，按下A进行反向对冲，%d\n', collision_avoidance_state);
        
        for i_f = 5:8
            tx = radius_ref_o*sin(2*pi*(i_f-1)/4);
            ty = radius_ref_o*cos(2*pi*(i_f-1)/4);
            tx0 = radius_ref_o*sin(2*pi*((i_f-1)/4 + diff_angle));
            ty0 = radius_ref_o*cos(2*pi*((i_f-1)/4 + diff_angle));
            diff_x = tx - tx0;
            diff_y = ty - ty0;
            tello_s(i_f).p_ref = [tx0+diff_x*percent; ty0+diff_y*percent; height_ref_uav_1];
%             p_ref(:, i_f) = [tx, ty, height_ref_uav_1];
        end

        for i_f = 1:4
            tx = radius_ref_o*sin(2*pi*(i_f-1/2)/4);
            ty = radius_ref_o*cos(2*pi*(i_f-1/2)/4);
            tx0 = radius_ref_o*sin(2*pi*((i_f-1/2)/4 + diff_angle));
            ty0 = radius_ref_o*cos(2*pi*((i_f-1/2)/4 + diff_angle));
            diff_x = tx - tx0;
            diff_y = ty - ty0;
            tello_s(i_f).p_ref = [tx0+diff_x*percent; ty0+diff_y*percent; height_ref_uav_1];
%             p_ref(:, i_f) = [tx, ty, height_ref_uav_1];
        end
        
        if(t >= T*1.1 && cmd.A == true)
            collision_avoidance_state = 1;
            t_collision_avoidance = t_now;
        end
    end

elseif (run_state == 4)
    safe_distance = 0.40;
    tello_s = tello_update_safe_distance(tello_s, safe_distance);

    height_ref_uav_1 = 1.35;
    dist_det = 0.9;
    t = t_now - t_collision_avoidance;
    T = 4.0;
    percent = min(max(t/T, 0), 1);
    if(min_state == 0)
        safe_distance = 0.30;
        fprintf('一字对冲任务-预备，按下A开始对冲，%d\n', collision_avoidance_state);
        for i_f = 1:4
            tello_s(i_f).p_ref = [-2*dist_det + (i_f-1)*dist_det; -1.5; height_ref_uav_1];
        end
        for i_f = 5:8
            tello_s(i_f).p_ref = [-1.5*dist_det + (i_f-5)*dist_det; 1.5; height_ref_uav_1];
        end
        if(cmd.A == true)
            min_state = 1;
            t_collision_avoidance = t_now;
        end
    elseif (min_state == 1)
        safe_distance = 0.10;
        fprintf('一字对冲任务-开始，奇数次对冲，按下A进行反向对冲，%d\n', collision_avoidance_state);
        for i_f = 1:4
            ty = 1.5;
            ty0 = -1.5;
            diff_y = ty - ty0;
            tello_s(i_f).p_ref = [-2*dist_det + (i_f-1)*dist_det; ty0+percent*diff_y; height_ref_uav_1];
        end
        for i_f = 5:8
            ty = -1.5;
            ty0 = 1.5;
            diff_y = ty - ty0;
            tello_s(i_f).p_ref = [-1.5*dist_det + (i_f-5)*dist_det; ty0+percent*diff_y; height_ref_uav_1];
        end
        if(t >= T*1.1 && cmd.A == true)
            min_state = 2;
            t_collision_avoidance = t_now;
        end
    elseif(min_state == 2)
        safe_distance = 0.10;
        fprintf('一字对冲任务-开始，偶数次对冲，按下A进行反向对冲，%d\n', collision_avoidance_state);
        for i_f = 1:4
            ty = -1.5;
            ty0 = 1.5;
            diff_y = ty - ty0;
            tello_s(i_f).p_ref = [-2*dist_det + (i_f-1)*dist_det; ty0+percent*diff_y; height_ref_uav_1];
        end
        for i_f = 5:8
            ty = 1.5;
            ty0 = -1.5;
            diff_y = ty - ty0;
            tello_s(i_f).p_ref = [-1.5*dist_det + (i_f-5)*dist_det; ty0+percent*diff_y; height_ref_uav_1];
        end
        if(t >= T*1.1 && cmd.A == true)
            min_state = 1;
            t_collision_avoidance = t_now;
        end
    end

elseif(run_state == 5)
    % 十字路口
    safe_distance = 0.4;
    tello_s = tello_update_safe_distance(tello_s, safe_distance);

    height_ref_uav_1 = 1.45;
    t = t_now - t_collision_avoidance;
    T = 4.0;
    percent = min(max(t/T, 0), 1);
    dis_det = 0.7;
    dis_x = 0.6;
    dis_y = 0.3;
    dis_base = 1.3;

    if(collision_avoidance_state == 0)
        fprintf('路口任务-预备，按下A对冲，%d\n', collision_avoidance_state);
        p_ref = [dis_x              , dis_base          , height_ref_uav_1;
                 dis_x              , dis_base+dis_det  , height_ref_uav_1;
                 -dis_x             , -dis_base         , height_ref_uav_1;
                 -dis_x             , -dis_base-dis_det , height_ref_uav_1;
                 dis_base           , -dis_y            , height_ref_uav_1;
                 dis_base+dis_det   , -dis_y            , height_ref_uav_1;
                 -dis_base          , dis_y             , height_ref_uav_1;
                 -dis_base-dis_det  , dis_y             , height_ref_uav_1;
                 ]';
        for i = 1:length(tello_s)
            tello_s(i).p_ref = p_ref(:, i);
        end

        if (cmd.A == true)
            collision_avoidance_state = 1;
            t_collision_avoidance = t_now;
        end

    elseif(collision_avoidance_state == 1)
        fprintf('路口任务-开始，奇数次对冲，按下A进行反向对冲，%d\n', collision_avoidance_state);
        diff = (2*dis_base+dis_det)*percent;
        p_ref = [dis_x                   , dis_base - diff          , height_ref_uav_1;
                 dis_x                   , dis_base+dis_det - diff  , height_ref_uav_1;
                 -dis_x                  , -dis_base + diff         , height_ref_uav_1;
                 -dis_x                  , -dis_base-dis_det + diff , height_ref_uav_1;
                 dis_base - diff         , -dis_y                   , height_ref_uav_1;
                 dis_base+dis_det - diff , -dis_y                   , height_ref_uav_1;
                 -dis_base + diff        , dis_y                    , height_ref_uav_1;
                 -dis_base-dis_det + diff, dis_y                    , height_ref_uav_1;
                 ]';
        for i = 1:length(tello_s)
            tello_s(i).p_ref = p_ref(:, i);
        end

        if (t >= T*1.1 && cmd.A == true)
            collision_avoidance_state = 2;
            t_collision_avoidance = t_now;
        end
    elseif(collision_avoidance_state == 2)
        fprintf('路口任务-开始，偶数次对冲，按下A进行反向对冲，%d\n', collision_avoidance_state);
        diff = (2*dis_base+dis_det)*percent;
        p_ref = [dis_x              , -dis_base-dis_det + diff, height_ref_uav_1;
                 dis_x              , -dis_base + diff        , height_ref_uav_1;
                 -dis_x             , dis_base+dis_det - diff , height_ref_uav_1;
                 -dis_x             , dis_base - diff         , height_ref_uav_1;
                 -dis_base-dis_det + diff , -dis_y            , height_ref_uav_1;
                 -dis_base + diff         , -dis_y            , height_ref_uav_1;
                 dis_base+dis_det - diff  , dis_y             , height_ref_uav_1;
                 dis_base - diff          , dis_y             , height_ref_uav_1;
                 ]';
        for i = 1:length(tello_s)
            tello_s(i).p_ref = p_ref(:, i);
        end

        if(t >= T*1.1 && cmd.A == true)
            collision_avoidance_state = 1;
            t_collision_avoidance = t_now;
        end
    end

elseif(run_state == 6)
    safe_distance = 0.40;
    tello_s = tello_update_safe_distance(tello_s, safe_distance);

    height_ref_uav_1 = 1.45;
    t = t_now - t_collision_avoidance;
    if (~run_flag)
        fprintf("杂乱任务-按A键运行.\n");
        p_ref(1:2, :) = trajectory(0,0.8);
        p_ref(3, :) = height_ref_uav_1*ones(1, length(tello_s));

        for i = 1:length(tello_s)
            tello_s(i).p_ref = p_ref(:, i);
        end
        if(cmd.A == true)
            run_flag = 1;
            t_collision_avoidance = t_now;
        end

    else
        fprintf("杂乱任务-按A键复位.\n");
        p_ref(1:2, :) = trajectory(t,0.8);
        p_ref(3, :) = height_ref_uav_1*ones(1, length(tello_s));
        
        for i = 1:length(tello_s)
            tello_s(i).p_ref = p_ref(:, i);
        end
        if(cmd.A == true && t >= 15)
            run_flag = 0;
            t_collision_avoidance = t_now;
        end

    end
end

% return;

%% 位置控制
u_aim = zeros(3, length(tello_s));
for i = 1:length(tello_s)
    u_aim(:, i) = -1.0 * (tello_s(i).info.p - tello_s(i).p_ref);
end

%% 安全滤波--每一架飞机

p_2d = zeros(2, length(tello_s));
for i = 1:length(tello_s)
    p_2d(:, i) = tello_s(i).info.p(1:2, 1);
end
u_aim_2d = u_aim(1:2, :);
% u_safe = centralized_safety_filter(p_2d, u_aim_2d, safe_distance);
[u_safe, ~] = distributed_safety_filter(p_2d, u_aim_2d, safe_distance, 100);
u_safe = reshape(u_safe, 2, []);
u_safe(3,:)    = u_aim(3,:);

% u_safe = u_aim;

% 速度PID控制 & 限幅速度指令
tello_s = tello_update_velocity_controller(tello_s, u_safe);

end
