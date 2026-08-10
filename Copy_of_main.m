% 添加目录
addpath(genpath("optitrack_c"));
addpath("velocity_controller");
addpath("peripheral");
addpath("follow_or_surround");
% addpath("cbf_2d");

% 清理遗留的句柄
close_handles_script;
close all; clear all; clc;

% 控制周期
ctrl_period = 50e-3;

% 手柄
joy  = vrjoystick(1);
cmd  = gamepad2uavcmd(joy);     % the command form gamepad

% tello initcmd

tello.command_port = 8889;
tello.udp_command  = udpport("LocalPort", tello.command_port);
global tello1_ip tello2_ip tello3_ip tello4_ip tello5_ip ...
    tello6_ip tello7_ip tello8_ip;

tello1_ip = '192.168.1.111';
tello2_ip = '192.168.1.112';
tello3_ip = '192.168.1.113';
tello4_ip = '192.168.1.114';
tello5_ip = '192.168.1.115';

tello6_ip = '192.168.1.121';
tello7_ip = '192.168.1.117';
tello8_ip = '192.168.1.119';

write(tello.udp_command, uint8('command'), tello1_ip, tello.command_port);
write(tello.udp_command, uint8('command'), tello2_ip, tello.command_port);
write(tello.udp_command, uint8('command'), tello3_ip, tello.command_port);
write(tello.udp_command, uint8('command'), tello4_ip, tello.command_port);
write(tello.udp_command, uint8('command'), tello5_ip, tello.command_port);

write(tello.udp_command, uint8('command'), tello6_ip, tello.command_port);
write(tello.udp_command, uint8('command'), tello7_ip, tello.command_port);
write(tello.udp_command, uint8('command'), tello8_ip, tello.command_port);

% init states
global record_x record_u record_cnt x1 x2 x3 x4 x5 x6 x7 x8;        % 记录数据
global main_begin run_state;                  % 计时
record_cnt = 0;
run_state  = 0;

% 初始化速度控制器
global v_ctrl1
v_ctrl1 = velocity_controller_init();
global v_ctrl2
v_ctrl2 = velocity_controller_init();
global v_ctrl3
v_ctrl3 = velocity_controller_init();
global v_ctrl4
v_ctrl4 = velocity_controller_init();
global v_ctrl5
v_ctrl5 = velocity_controller_init();

global v_ctrl6
v_ctrl6 = velocity_controller_init();
global v_ctrl7
v_ctrl7 = velocity_controller_init();
global v_ctrl8
v_ctrl8 = velocity_controller_init();

global safe_distance
safe_distance = 0.3;
global is_crash
is_crash = false;
global p_r_uav1
p_r_uav1 = [0;0;0];
global p_r_uav2
p_r_uav2 = [0;0;0];
global p_r_uav3
p_r_uav3 = [0;0;0];

%% optitrack
%   本地运行，客户端和主机端都为'127.0.0.1' 
%   host ip, client ip
natnetclient = init_optitrack('192.168.1.212', '192.168.1.200');    
[p, q, fTimestamp] = getdata_from_optitrack(natnetclient);

x1 = plant_info([], p(:,1), q(:,1), fTimestamp, 0.0, ctrl_period);
x2 = plant_info([], p(:,2), q(:,2), fTimestamp, 0.0, ctrl_period);
x3 = plant_info([], p(:,3), q(:,3), fTimestamp, 0.0, ctrl_period);
x4 = plant_info([], p(:,4), q(:,4), fTimestamp, 0.0, ctrl_period);
x5 = plant_info([], p(:,5), q(:,5), fTimestamp, 0.0, ctrl_period);

x6 = plant_info([], p(:,6), q(:,6), fTimestamp, 0.0, ctrl_period);
x7 = plant_info([], p(:,7), q(:,7), fTimestamp, 0.0, ctrl_period);
x8 = plant_info([], p(:,8), q(:,8), fTimestamp, 0.0, ctrl_period);

[x1, x2, x3, x4, x5, x6, x7, x8] = update_from_optitrack(natnetclient, 0.0, ctrl_period, x1, x2, x3, x4, x5, x6, x7, x8);

global p_last q_last t_0 t_1 t_2;
t_0 = 0; t_1 = 0 ; t_2 = 0;
p_last = p;
q_last = q;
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
    "timerfcn", @(obj, event)timer_callback(obj, event, tello, natnetclient, joy, ctrl_period));

% 安全相关
global u_safe_1 u_safe_2 u_safe_3 u_safe_4 u_safe_5 u_safe_6 u_safe_7 u_safe_8;
u_safe_1 = zeros(3,1);
u_safe_2 = zeros(3,1);
u_safe_3 = zeros(3,1);
u_safe_4 = zeros(3,1);
u_safe_5 = zeros(3,1);
u_safe_6 = zeros(3,1);
u_safe_7 = zeros(3,1);
u_safe_8 = zeros(3,1);

figure(1); hold on; axis equal; xlabel('x');ylabel('y');zlabel('z'); view(3); axis([-2, 2, -2, 2, 0, 3]);
h(1) = animatedline('color', 'r', 'linewidth', 1, 'linestyle', '-');
h(2) = animatedline('color', 'b', 'linewidth', 1, 'linestyle', '--');
h(3) = animatedline('color', 'c', 'linewidth', 1, 'linestyle', ':');
h(4) = animatedline('color', 'k', 'linewidth', 1, 'linestyle', '-.');
h(5) = animatedline('color', 'm', 'linewidth', 1, 'linestyle', '-');
h_position = plot(0,0,'linestyle','none', 'marker', 'o', 'markersize', 10);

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
        write(tello.udp_command, uint8('takeoff'), tello1_ip, tello.command_port);
        write(tello.udp_command, uint8('takeoff'), tello2_ip, tello.command_port);
        write(tello.udp_command, uint8('takeoff'), tello3_ip, tello.command_port);
        write(tello.udp_command, uint8('takeoff'), tello4_ip, tello.command_port);
        write(tello.udp_command, uint8('takeoff'), tello5_ip, tello.command_port);

        write(tello.udp_command, uint8('takeoff'), tello6_ip, tello.command_port);
        write(tello.udp_command, uint8('takeoff'), tello7_ip, tello.command_port);
        write(tello.udp_command, uint8('takeoff'), tello8_ip, tello.command_port);
    elseif(run_state == 0)
        % 降落
        write(tello.udp_command, uint8('land'), tello1_ip, tello.command_port);
        write(tello.udp_command, uint8('land'), tello2_ip, tello.command_port);
        write(tello.udp_command, uint8('land'), tello3_ip, tello.command_port);
        write(tello.udp_command, uint8('land'), tello4_ip, tello.command_port);
        write(tello.udp_command, uint8('land'), tello5_ip, tello.command_port);

        write(tello.udp_command, uint8('land'), tello6_ip, tello.command_port);
        write(tello.udp_command, uint8('land'), tello7_ip, tello.command_port);
        write(tello.udp_command, uint8('land'), tello8_ip, tello.command_port);
    else
        % 正常控制
        send_tello_rccontrol(tello, tello1_ip, v_ctrl1);
        send_tello_rccontrol(tello, tello2_ip, v_ctrl2);
        send_tello_rccontrol(tello, tello3_ip, v_ctrl3);
        send_tello_rccontrol(tello, tello4_ip, v_ctrl4);
        send_tello_rccontrol(tello, tello5_ip, v_ctrl5);

        send_tello_rccontrol(tello, tello6_ip, v_ctrl6);
        send_tello_rccontrol(tello, tello7_ip, v_ctrl7);
        send_tello_rccontrol(tello, tello8_ip, v_ctrl8);
    end
    % 延迟一段时间
    pause(ctrl_period - (toc(main_begin) - t_now));
end

stop(timer_handle);
delete(timer_handle);

% 关闭所有句柄
close_handles_script;

record_name = ['E', char(datetime('now', 'Format', 'yyMMdd_HHmmss')), '.mat'];
fprintf('Write logfile ``%s'''' \n', record_name);
save(record_name, "record_x", "record_u", "record_cnt");


function timer_callback(obj, event, tello, natnetclient, joy, ctrl_period)

global record_x record_u record_cnt x1 x2 x3 x4 x5 x6 x7 x8 u;
global v_ctrl1 v_ctrl2 v_ctrl3 v_ctrl4 v_ctrl5 v_ctrl6 v_ctrl7 v_ctrl8;
global tello1_ip tello2_ip tello3_ip tello4_ip tello5_ip tello6_ip tello7_ip tello8_ip;

global p_last q_last t_0 t_1 t_2;
global main_begin run_state;

% 安全滤波相关参数
global vx_r_global1 vy_r_global1 vz_r_global1; vx_r_global1 = 0; vy_r_global1 = 0; vz_r_global1 = 0;
global vx_r_global2 vy_r_global2 vz_r_global2; vx_r_global2 = 0; vy_r_global2 = 0; vz_r_global2 = 0;
global vx_r_global3 vy_r_global3 vz_r_global3; vx_r_global3 = 0; vy_r_global3 = 0; vz_r_global3 = 0;
global vx_r_global4 vy_r_global4 vz_r_global4; vx_r_global4 = 0; vy_r_global4 = 0; vz_r_global4 = 0;
global vx_r_global5 vy_r_global5 vz_r_global5; vx_r_global5 = 0; vy_r_global5 = 0; vz_r_global5 = 0;

global vx_r_global6 vy_r_global6 vz_r_global6; vx_r_global6 = 0; vy_r_global6 = 0; vz_r_global6 = 0;
global vx_r_global7 vy_r_global7 vz_r_global7; vx_r_global7 = 0; vy_r_global7 = 0; vz_r_global7 = 0;
global vx_r_global8 vy_r_global8 vz_r_global8; vx_r_global8 = 0; vy_r_global8 = 0; vz_r_global8 = 0;

global p_r_uav1 p_r_uav2 p_r_uav3;
global safe_distance

% this_loop = tic;
record_cnt = record_cnt + 1;
global t_controller;
global is_crash;


% wusi 240401
global p_ref;   % 记录轨迹点设定值;
global t_formation formation_state;
global t_collision_avoidance collision_avoidance_state min_state run_flag;
height_ref = 1.2;   % 高度
radius_ref = 1.2;   % 内圈半径
radius_ref_o = 2.0;   % 外圈半径
p_ref = zeros(3, 8);
for i_f = 1:4
    p_ref(:, i_f) = [radius_ref*sin(2*pi*(i_f-1)/4); radius_ref*cos(2*pi*(i_f-1)/4); height_ref];
end
for i_f = 5:8
    p_ref(:, i_f) = [radius_ref_o*sin(2*pi*(i_f-1)/4); radius_ref_o*cos(2*pi*(i_f-1)/4); height_ref];
end


t_now = toc(main_begin);
t_controller = t_now;


% 从OptiTrack更新反馈信息
% [p, q, fTimestamp] = getdata_from_optitrack(natnetclient);
[x1, x2, x3, x4, x5, x6, x7, x8] = update_from_optitrack(natnetclient, 0.0, ctrl_period, x1, x2, x3, x4, x5, x6, x7, x8);

% 从xbox手柄读取控制命令
cmd  = gamepad2uavcmd(joy); % the command form gamepad

% control
if(cmd.start == true)
    run_state = 1; 
    v_ctrl1 = velocity_controller_init();
    v_ctrl2 = velocity_controller_init();
    v_ctrl3 = velocity_controller_init();
    v_ctrl4 = velocity_controller_init();
    v_ctrl5 = velocity_controller_init();

    v_ctrl6 = velocity_controller_init();
    v_ctrl7 = velocity_controller_init();
    v_ctrl8 = velocity_controller_init();

    send_tello_rccontrol(tello, tello1_ip, v_ctrl1);
    send_tello_rccontrol(tello, tello2_ip, v_ctrl2);
    send_tello_rccontrol(tello, tello3_ip, v_ctrl3);
    send_tello_rccontrol(tello, tello4_ip, v_ctrl4);
    send_tello_rccontrol(tello, tello5_ip, v_ctrl5);

    send_tello_rccontrol(tello, tello6_ip, v_ctrl6);
    send_tello_rccontrol(tello, tello7_ip, v_ctrl7);
    send_tello_rccontrol(tello, tello8_ip, v_ctrl8);
    fprintf('起飞.\n');

elseif(cmd.back == true)
    run_state = 0;
    fprintf('降落.\n');

elseif(cmd.X == true && cmd.RB == true)
    run_state = 3;
    is_crash = false;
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
    min_state = 1;
    fprintf('一字对冲.\n');

elseif(cmd.B == true && cmd.RB == true)
    run_state = 5;
    t_collision_avoidance = t_now;
    collision_avoidance_state = 1;
    fprintf('十字路口.\n');

elseif(cmd.X == true && cmd.LB == true) 
    run_state = 6;
    t_collision_avoidance = t_now;
    run_flag = 0;
    fprintf('胡乱飞行.\n');
end

if(run_state == 3)
    % 编队任务
    safe_distance = 0.4;
    t = t_now - t_formation;
    if(formation_state == 1)
        fprintf('编队任务-定位阶段，按A进入公转阶段,%d,%f\n', formation_state, t);
        safe_distance = 0.4;

        for i_f = 1:4
            p_ref(:, i_f) = [radius_ref*sin(2*pi*(i_f-1)/4); radius_ref*cos(2*pi*(i_f-1)/4); height_ref];
        end
        for i_f = 5:8
            p_ref(:, i_f) = [radius_ref_o*sin(2*pi*(i_f-1)/4); radius_ref_o*cos(2*pi*(i_f-1)/4); height_ref];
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
            p_ref(:, i_f) = [radius_ref*sin(2*pi*(i_f-1)/4+2*pi*t/T); radius_ref*cos(2*pi*(i_f-1)/4+2*pi*t/T); height_ref];
        end

        for i_f = 5:8  % 外圈
            T = 14.0;
            p_ref(:, i_f) = [radius_ref_o*sin(2*pi*(i_f-1)/4-2*pi*t/T); radius_ref_o*cos(2*pi*(i_f-1)/4-2*pi*t/T); height_ref];
        end

        if(t >= 1.8*T || cmd.B == true)
            formation_state = 3;
        end

    elseif(formation_state == 3)    % 大圆圈编队
        fprintf('编队任务-编队结束，等待进入对冲阶段,%d,%f\n', formation_state, t);

        for i_f = 5:8
            p_ref(:, i_f) = [radius_ref_o*sin(2*pi*(i_f-1)/4); radius_ref_o*cos(2*pi*(i_f-1)/4); height_ref];
        end

        for i_f = 1:4
            p_ref(:, i_f) = [radius_ref_o*sin(2*pi*(i_f-1/2)/4); radius_ref_o*cos(2*pi*(i_f-1/2)/4); height_ref];
        end

    end

elseif(run_state == 2)
    % 对冲
    safe_distance = 0.40;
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
            p_ref(:, i_f) = [tx0+diff_x*percent, ty0+diff_y*percent, height_ref_uav_1];
%             p_ref(:, i_f) = [tx, ty, height_ref_uav_1];
        end

        for i_f = 1:4
            tx0 = radius_ref_o*sin(2*pi*(i_f-1/2)/4);
            ty0 = radius_ref_o*cos(2*pi*(i_f-1/2)/4);
            tx = radius_ref_o*sin(2*pi*((i_f-1/2)/4 + diff_angle));
            ty = radius_ref_o*cos(2*pi*((i_f-1/2)/4 + diff_angle));
            diff_x = tx - tx0;
            diff_y = ty - ty0;
            p_ref(:, i_f) = [tx0+diff_x*percent, ty0+diff_y*percent, height_ref_uav_1];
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
            p_ref(:, i_f) = [tx0+diff_x*percent, ty0+diff_y*percent, height_ref_uav_1];
%             p_ref(:, i_f) = [tx, ty, height_ref_uav_1];
        end

        for i_f = 1:4
            tx = radius_ref_o*sin(2*pi*(i_f-1/2)/4);
            ty = radius_ref_o*cos(2*pi*(i_f-1/2)/4);
            tx0 = radius_ref_o*sin(2*pi*((i_f-1/2)/4 + diff_angle));
            ty0 = radius_ref_o*cos(2*pi*((i_f-1/2)/4 + diff_angle));
            diff_x = tx - tx0;
            diff_y = ty - ty0;
            p_ref(:, i_f) = [tx0+diff_x*percent, ty0+diff_y*percent, height_ref_uav_1];
%             p_ref(:, i_f) = [tx, ty, height_ref_uav_1];
        end
        
        if(t >= T*1.1 && cmd.A == true)
            collision_avoidance_state = 1;
            t_collision_avoidance = t_now;
        end
    end

elseif (run_state == 4)
    safe_distance = 0.5;
    height_ref_uav_1 = 1.35;
    dist_det = 0.9;
    t = t_now - t_collision_avoidance;
    T = 4.0;
    percent = min(max(t/T, 0), 1);
    if (min_state == 1)
        fprintf('一字对冲任务-开始，奇数次对冲，按下A进行反向对冲，%d\n', collision_avoidance_state);
        for i_f = 1:4
            p_ref(:, i_f) = [-2*dist_det + (i_f-1)*dist_det, -1.5, height_ref_uav_1];
        end
        for i_f = 5:8
            p_ref(:, i_f) = [-1.5*dist_det + (i_f-5)*dist_det, 1.5, height_ref_uav_1];
        end
        if(t >= T*1.1 && cmd.A == true)
            min_state = 2;
            t_collision_avoidance = t_now;
        end
    elseif(min_state == 2)
        fprintf('一字对冲任务-开始，偶数次对冲，按下A进行反向对冲，%d\n', collision_avoidance_state);
        for i_f = 1:4
            p_ref(:, i_f) = [-2*dist_det + (i_f-1)*dist_det, 1.5, height_ref_uav_1];
        end
        for i_f = 5:8
            p_ref(:, i_f) = [-1.5*dist_det + (i_f-5)*dist_det, -1.5, height_ref_uav_1];
        end
        if(t >= T*1.1 && cmd.A == true)
            min_state = 1;
            t_collision_avoidance = t_now;
        end
    end

elseif(run_state == 5)
    % 十字路口
    safe_distance = 0.4;
    height_ref_uav_1 = 1.45;
    t = t_now - t_collision_avoidance;
    T = 4.0;
    percent = min(max(t/T, 0), 1);
    dis_det = 0.7;
    dis_x = 0.6;
    dis_y = 0.3;
    dis_base = 1.3;
    if(collision_avoidance_state == 1)
        fprintf('路口任务-开始，奇数次对冲，按下A进行反向对冲，%d\n', collision_avoidance_state);
        
        p_ref = [dis_x              , dis_base          , height_ref_uav_1;
                 dis_x              , dis_base+dis_det  , height_ref_uav_1;
                 -dis_x             , -dis_base         , height_ref_uav_1;
                 -dis_x             , -dis_base-dis_det , height_ref_uav_1;
                 dis_base           , -dis_y            , height_ref_uav_1;
                 dis_base+dis_det   , -dis_y            , height_ref_uav_1;
                 -dis_base          , dis_y             , height_ref_uav_1;
                 -dis_base-dis_det  , dis_y             , height_ref_uav_1;
                 ]';

        if (t >= T*1.1 && cmd.A == true)
            collision_avoidance_state = 2;
            t_collision_avoidance = t_now;
        end
    elseif(collision_avoidance_state == 2)
        fprintf('路口任务-开始，偶数次对冲，按下A进行反向对冲，%d\n', collision_avoidance_state);
        
        p_ref = [dis_x              , -dis_base-dis_det , height_ref_uav_1;
                 dis_x              , -dis_base         , height_ref_uav_1;
                 -dis_x             , dis_base+dis_det  , height_ref_uav_1;
                 -dis_x             , dis_base          , height_ref_uav_1;
                 -dis_base-dis_det  , -dis_y            , height_ref_uav_1;
                 -dis_base          , -dis_y            , height_ref_uav_1;
                 dis_base+dis_det   , dis_y             , height_ref_uav_1;
                 dis_base           , dis_y             , height_ref_uav_1;
                 ]';
        
        if(t >= T*1.1 && cmd.A == true)
            collision_avoidance_state = 1;
            t_collision_avoidance = t_now;
        end
    end

elseif(run_state == 6)
    safe_distance = 0.40;
    height_ref_uav_1 = 1.45;
    t = t_now - t_collision_avoidance;
    if (~run_flag)
        fprintf("杂乱任务-按A键运行.\n");
        p_ref = [0 2 height_ref_uav_1;
                2 -1 height_ref_uav_1;
                -2 2 height_ref_uav_1;
                -2 -2 height_ref_uav_1;
                1 2 height_ref_uav_1;
                0 -2 height_ref_uav_1;
                2 2 height_ref_uav_1;
                2 0 height_ref_uav_1]';
        if(cmd.A == true)
            run_flag = 1;
            t_collision_avoidance = t_now;
        end

    else
        fprintf("杂乱任务-按A键复位.\n");
        p_ref(1:2, :) = getPositions(t);
        p_ref(3, :) = height_ref_uav_1*ones(1,8);
        if(cmd.A == true && t >= 15)
            run_flag = 0;
            t_collision_avoidance = t_now;
        end

    end
end

% return;

% 位置控制
vx_r_global1 = -1.00*(x1.p(1)-p_ref(1, 1));
vy_r_global1 = -1.00*(x1.p(2)-p_ref(2, 1));
vz_r_global1 = -1.00*(x1.p(3)-p_ref(3, 1));
vx_r_global2 = -1.00*(x2.p(1)-p_ref(1, 2));
vy_r_global2 = -1.00*(x2.p(2)-p_ref(2, 2));
vz_r_global2 = -1.00*(x2.p(3)-p_ref(3, 2));
vx_r_global3 = -1.00*(x3.p(1)-p_ref(1, 3));
vy_r_global3 = -1.00*(x3.p(2)-p_ref(2, 3));
vz_r_global3 = -1.00*(x3.p(3)-p_ref(3, 3));
vx_r_global4 = -1.00*(x4.p(1)-p_ref(1, 4));
vy_r_global4 = -1.00*(x4.p(2)-p_ref(2, 4));
vz_r_global4 = -1.00*(x4.p(3)-p_ref(3, 4));
vx_r_global5 = -1.00*(x5.p(1)-p_ref(1, 5));
vy_r_global5 = -1.00*(x5.p(2)-p_ref(2, 5));
vz_r_global5 = -1.00*(x5.p(3)-p_ref(3, 5));

vx_r_global6 = -1.00*(x6.p(1)-p_ref(1, 6));
vy_r_global6 = -1.00*(x6.p(2)-p_ref(2, 6));
vz_r_global6 = -1.00*(x6.p(3)-p_ref(3, 6));
vx_r_global7 = -1.00*(x7.p(1)-p_ref(1, 7));
vy_r_global7 = -1.00*(x7.p(2)-p_ref(2, 7));
vz_r_global7 = -1.00*(x7.p(3)-p_ref(3, 7));
vx_r_global8 = -1.00*(x8.p(1)-p_ref(1, 8));
vy_r_global8 = -1.00*(x8.p(2)-p_ref(2, 8));
vz_r_global8 = -1.00*(x8.p(3)-p_ref(3, 8));

%% 安全滤波--每一架飞机
%{
           ********************************智能单体安全滤波器--一阶积分器模型******************************
          调用函数： [A_fea, b_fea, u_safe] = safety_filter(agent_index, pos_all, u_aim, safe_distance)
          依次传入以下数据：
          1、agent_index：第i架需要安全滤波的飞机
          2、pos_all：所有智能体的位置--列向量表示
          3、u_aim：智能单体的标称控制指令--列向量表示  vx vy vz
          4、safe_distance：安全裕度
%}

p = [x1.p, x2.p, x3.p, x4.p, x5.p, x6.p, x7.p, x8.p];
p_2d = p(1:2,:);
global u_safe_1 u_safe_2 u_safe_3 u_safe_4 u_safe_5 u_safe_6 u_safe_7 u_safe_8;

% 安全控制
% cui: 此处修改为集中式
u_aim_1 = [vx_r_global1;vy_r_global1;vz_r_global1];
u_aim_2 = [vx_r_global2;vy_r_global2;vz_r_global2];
u_aim_3 = [vx_r_global3;vy_r_global3;vz_r_global3];
u_aim_4 = [vx_r_global4;vy_r_global4;vz_r_global4];
u_aim_5 = [vx_r_global5;vy_r_global5;vz_r_global5];

u_aim_6 = [vx_r_global6;vy_r_global6;vz_r_global6];
u_aim_7 = [vx_r_global7;vy_r_global7;vz_r_global7];
u_aim_8 = [vx_r_global8;vy_r_global8;vz_r_global8];

u_aim = [u_aim_1, u_aim_2,u_aim_3,u_aim_4,u_aim_5,u_aim_6,u_aim_7,u_aim_8];
u_aim_2d = u_aim(1:2, :);

u_safe = centralized_safety_filter(p_2d, u_aim_2d, safe_distance);
% [u_safe, ~] = distributed_safety_filter(p_2d, u_aim_2d, safe_distance, 100);
u_safe_1(1:2) = u_safe(1:2);
u_safe_2(1:2) = u_safe(3:4);
u_safe_3(1:2) = u_safe(5:6);
u_safe_4(1:2) = u_safe(7:8);
u_safe_5(1:2) = u_safe(9:10);
u_safe_6(1:2) = u_safe(11:12);
u_safe_7(1:2) = u_safe(13:14);
u_safe_8(1:2) = u_safe(15:16);

% fprintf('速度PID控制\n');
v_ctrl1 = velocity_controller_run(v_ctrl1, ctrl_period,  ...
    u_safe_1(1), u_safe_1(2), u_safe_1(3), 0, ...
    x1.v(1), x1.v(2), x1.v(3), x1.angle(3));
v_ctrl2 = velocity_controller_run(v_ctrl2, ctrl_period,  ...
    u_safe_2(1), u_safe_2(2), u_safe_2(3), 0, ...
    x2.v(1), x2.v(2), x2.v(3), x2.angle(3));
v_ctrl3 = velocity_controller_run(v_ctrl3, ctrl_period,  ...
    u_safe_3(1), u_safe_3(2), u_safe_3(3), 0, ...
    x3.v(1), x3.v(2), x3.v(3), x3.angle(3));
v_ctrl4 = velocity_controller_run(v_ctrl4, ctrl_period,  ...
    u_safe_4(1), u_safe_4(2), u_safe_4(3), 0, ...
    x4.v(1), x4.v(2), x4.v(3), x4.angle(3));
v_ctrl5 = velocity_controller_run(v_ctrl5, ctrl_period,  ...
    u_safe_5(1), u_safe_5(2), u_safe_5(3), 0, ...
    x5.v(1), x5.v(2), x5.v(3), x5.angle(3));

v_ctrl6 = velocity_controller_run(v_ctrl6, ctrl_period,  ...
    u_safe_6(1), u_safe_6(2), u_safe_6(3), 0, ...
    x6.v(1), x6.v(2), x6.v(3), x6.angle(3));
v_ctrl7 = velocity_controller_run(v_ctrl7, ctrl_period,  ...
    u_safe_7(1), u_safe_7(2), u_safe_7(3), 0, ...
    x7.v(1), x7.v(2), x7.v(3), x7.angle(3));
v_ctrl8 = velocity_controller_run(v_ctrl8, ctrl_period,  ...
    u_safe_8(1), u_safe_8(2), u_safe_8(3), 0, ...
    x8.v(1), x8.v(2), x8.v(3), x8.angle(3));

%% 限幅速度指令
% fprintf('生成命令\n');
v_ctrl1.roll_in     = clamp100(v_ctrl1.roll_in);
v_ctrl1.pitch_in    = clamp100(v_ctrl1.pitch_in);
v_ctrl1.throttle_in = clamp100(v_ctrl1.throttle_in);
v_ctrl1.yaw_in      = clamp100(v_ctrl1.yaw_in);

v_ctrl2.roll_in     = clamp100(v_ctrl2.roll_in);
v_ctrl2.pitch_in    = clamp100(v_ctrl2.pitch_in);
v_ctrl2.throttle_in = clamp100(v_ctrl2.throttle_in);
v_ctrl2.yaw_in      = clamp100(v_ctrl2.yaw_in);

v_ctrl3.roll_in     = clamp100(v_ctrl3.roll_in);
v_ctrl3.pitch_in    = clamp100(v_ctrl3.pitch_in);
v_ctrl3.throttle_in = clamp100(v_ctrl3.throttle_in);
v_ctrl3.yaw_in      = clamp100(v_ctrl3.yaw_in);

v_ctrl4.roll_in     = clamp100(v_ctrl4.roll_in);
v_ctrl4.pitch_in    = clamp100(v_ctrl4.pitch_in);
v_ctrl4.throttle_in = clamp100(v_ctrl4.throttle_in);
v_ctrl4.yaw_in      = clamp100(v_ctrl4.yaw_in);

v_ctrl5.roll_in     = clamp100(v_ctrl5.roll_in);
v_ctrl5.pitch_in    = clamp100(v_ctrl5.pitch_in);
v_ctrl5.throttle_in = clamp100(v_ctrl5.throttle_in);
v_ctrl5.yaw_in      = clamp100(v_ctrl5.yaw_in);

v_ctrl6.roll_in     = clamp100(v_ctrl6.roll_in);
v_ctrl6.pitch_in    = clamp100(v_ctrl6.pitch_in);
v_ctrl6.throttle_in = clamp100(v_ctrl6.throttle_in);
v_ctrl6.yaw_in      = clamp100(v_ctrl6.yaw_in);

v_ctrl7.roll_in     = clamp100(v_ctrl7.roll_in);
v_ctrl7.pitch_in    = clamp100(v_ctrl7.pitch_in);
v_ctrl7.throttle_in = clamp100(v_ctrl7.throttle_in);
v_ctrl7.yaw_in      = clamp100(v_ctrl7.yaw_in);

v_ctrl8.roll_in     = clamp100(v_ctrl8.roll_in);
v_ctrl8.pitch_in    = clamp100(v_ctrl8.pitch_in);
v_ctrl8.throttle_in = clamp100(v_ctrl8.throttle_in);
v_ctrl8.yaw_in      = clamp100(v_ctrl8.yaw_in);

end


function send_tello_rccontrol(tello,ip, u)
cmd = sprintf('rc %d %d %d %d', u.roll_in, u.pitch_in, u.throttle_in, u.yaw_in);
write(tello.udp_command, uint8(cmd), ip, tello.command_port);
end

function value = clamp100(value)
value = max(-100, min(100, round(value)));
end
