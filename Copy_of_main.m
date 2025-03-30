% 添加目录
addpath("optitrack");
addpath("velocity_controller");
addpath("peripheral");

% 清理遗留的句柄
close_handles_script;
close all; clear all; clc;

% 控制周期
ctrl_period = 50e-3;

% 手柄
joy  = vrjoystick(1);
cmd  = gamepad2uavcmd(joy); % the command form gamepad

% tello init
tello.command_port = 8889;
tello.udp_command  = udpport("LocalPort", tello.command_port);
global tello1_ip tello2_ip tello3_ip tello4_ip tello5_ip;
tello1_ip = '192.168.1.111';
tello2_ip = '192.168.1.112';
tello3_ip = '192.168.1.113';
tello4_ip = '192.168.1.114';
tello5_ip = '192.168.1.115';
write(tello.udp_command, uint8('command'), tello1_ip, tello.command_port);
write(tello.udp_command, uint8('command'), tello2_ip, tello.command_port);
write(tello.udp_command, uint8('command'), tello3_ip, tello.command_port);
write(tello.udp_command, uint8('command'), tello4_ip, tello.command_port);
write(tello.udp_command, uint8('command'), tello5_ip, tello.command_port);
% init states
global record_x record_u record_cnt x1 x2 x3 x4 x5;        % 记录数据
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

% optitrack
natnetclient = init_optitrack('192.168.1.100', '192.168.1.102');
[p, q, fTimestamp] = getdata_from_optitrack(natnetclient);

global p_last q_last;
p_last = p;
q_last = q;
if(size(p, 2) ~= 5)
    error('初始化时，OptiTrack的反馈数量与设定数量不符，退出程序');
end

x1 = plant_info([], p(:,1), q(:,1), fTimestamp, 0.0, ctrl_period);
x2 = plant_info([], p(:,2), q(:,2), fTimestamp, 0.0, ctrl_period);
x3 = plant_info([], p(:,3), q(:,3), fTimestamp, 0.0, ctrl_period);
x4 = plant_info([], p(:,4), q(:,4), fTimestamp, 0.0, ctrl_period);
x5 = plant_info([], p(:,5), q(:,5), fTimestamp, 0.0, ctrl_period);

% timer
timer_handle = timer("ExecutionMode", "fixedRate", "Period", ctrl_period, ...
    "timerfcn", @(obj, event)timer_callback(obj, event, tello, natnetclient, joy, ctrl_period));

% 画图
h = graphic([], x1, v_ctrl1, run_state, 0);
main_begin = tic;
start(timer_handle);
while true
    t_now = toc(main_begin);
    % 更新图像
    h = graphic(h, x1, v_ctrl1, run_state, t_now);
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
global record_x record_u record_cnt x1 x2 x3 x4 x5 u;
global main_begin run_state control_state instruct;
global v_ctrl1 v_ctrl2 v_ctrl3 v_ctrl4 v_ctrl5 ;
global tello1_ip tello2_ip tello3_ip tello4_ip tello5_ip;
global p_last q_last t_0;
t_0 = 0;
% 安全滤波相关参数
global vx_r_global1 vy_r_global1 vz_r_global1;vx_r_global1 = 0; vy_r_global1 = 0; vz_r_global1 = 0;
global vx_r_global2 vy_r_global2 vz_r_global2;vx_r_global2 = 0; vy_r_global2 = 0; vz_r_global2 = 0;
global vx_r_global3 vy_r_global3 vz_r_global3;vx_r_global3 = 0; vy_r_global3 = 0; vz_r_global3 = 0;
global vx_r_global4 vy_r_global4 vz_r_global4;vx_r_global4 = 0; vy_r_global4 = 0; vz_r_global4 = 0;
global vx_r_global5 vy_r_global5 vz_r_global5;vx_r_global5 = 0; vy_r_global5 = 0; vz_r_global5 = 0;

record_cnt = record_cnt + 1;

t_now = toc(main_begin);

% 从OptiTrack更新反馈信息
[p, q, fTimestamp] = getdata_from_optitrack(natnetclient);
if(all(size(p)==size(p_last)))
    p_last = p;
    q_last = q;
else
    warning('OptiTrack反馈数据存在丢失现象.\n');
    p = p_last;
    q = q_last;
end
x1 = plant_info(x1, p(:,1), q(:,1), fTimestamp, t_now, ctrl_period);
x2 = plant_info(x2, p(:,2), q(:,2), fTimestamp, t_now, ctrl_period);
x3 = plant_info(x3, p(:,3), q(:,3), fTimestamp, t_now, ctrl_period);
x4 = plant_info(x4, p(:,4), q(:,4), fTimestamp, t_now, ctrl_period);
x5 = plant_info(x5, p(:,5), q(:,5), fTimestamp, t_now, ctrl_period);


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
    send_tello_rccontrol(tello, tello1_ip, v_ctrl1);
    send_tello_rccontrol(tello, tello2_ip, v_ctrl2);
    send_tello_rccontrol(tello, tello3_ip, v_ctrl3);
    send_tello_rccontrol(tello, tello4_ip, v_ctrl4);
    send_tello_rccontrol(tello, tello5_ip, v_ctrl5);
    fprintf('起飞.\n');
elseif(cmd.back == true)
    run_state = 0;
    fprintf('降落.\n');
elseif(cmd.A == true && cmd.RB == true)
    run_state = 11;
    fprintf('编队.\n');
elseif(cmd.X == true && cmd.RB == true)
    run_state = 12;
    fprintf('暂无.\n');
elseif(cmd.LB == true && cmd.RB == true)
    run_state = 15;
    fprintf('手动控制.\n');
elseif(cmd.Y == true && cmd.RB == true)
    run_state = 26;
    fprintf('追击.\n');
elseif(cmd.X == true && cmd.A == true)
    run_state = 99;
    fprintf('急停.\n');
end

% 多架飞机环绕原点1.5m飞行，20s一圈
% if(run_state == 11)
%     t_now-t_0
%     vx_r_global1 = -2.0*(x1.p(1)-1.5*sin(0+(t_now-t_0)*1*pi/10));
%     vy_r_global1 = -2.0*(x1.p(2)-1.5*cos(0+(t_now-t_0)*1*pi/10));
%     vz_r_global1 = -2.0*(x1.p(3)-(0.9+0.3*sin(t_now*2*pi/5)));
%
%     vx_r_global2 = -2.0*(x2.p(1)-1.5*sin(8*pi/5+(t_now-t_0)*1*pi/10));
%     vy_r_global2 = -2.0*(x2.p(2)-1.5*cos(8*pi/5+(t_now-t_0)*1*pi/10));
%     vz_r_global2 = -2.0*(x2.p(3)-(0.9+0.3*sin(t_now*2*pi/5)));
%
%     vx_r_global3 = -2.0*(x3.p(1)-1.5*sin(6*pi/5+(t_now-t_0)*1*pi/10));
%     vy_r_global3 = -2.0*(x3.p(2)-1.5*cos(6*pi/5+(t_now-t_0)*1*pi/10));
%     vz_r_global3 = -2.0*(x3.p(3)-(0.9+0.3*sin(t_now*2*pi/5)));
%
%     vx_r_global4 = -2.0*(x4.p(1)-1.5*sin(4*pi/5+(t_now-t_0)*1*pi/10));
%     vy_r_global4 = -2.0*(x4.p(2)-1.5*cos(4*pi/5+(t_now-t_0)*1*pi/10));
%     vz_r_global4 = -2.0*(x4.p(3)-(0.9+0.3*sin(t_now*2*pi/5)));
%
%     vx_r_global5 = -2.0*(x5.p(1)-1.5*sin(2*pi/5+(t_now-t_0)*1*pi/10));
%     vy_r_global5 = -2.0*(x5.p(2)-1.5*cos(2*pi/5+(t_now-t_0)*1*pi/10));
%     vz_r_global5 = -2.0*(x5.p(3)-(0.9+0.3*sin(t_now*2*pi/5)));
if(run_state == 11)
    if(cmd.A == true)
        instruct  =  1;         % 1 复位
    elseif(cmd.X == true)
        instruct  =  2;         % 2 圆周起伏运动
    elseif(cmd.Y == true)
        instruct  =  3;         % 3 同步旋转
    elseif(cmd.B == true)
        instruct  =  4;         % 4 换位
    end
    if(instruct  ==  1)
        bias = 0.0;
        vx_r_global1 = -2.0*(x1.p(1)-1.5*sin(0+bias));
        vy_r_global1 = -2.0*(x1.p(2)-1.5*cos(0+bias));
        vz_r_global1 = -2.0*(x1.p(3)-0.9);

        vx_r_global2 = -2.0*(x2.p(1)-1.5*sin(2*pi/5+bias));
        vy_r_global2 = -2.0*(x2.p(2)-1.5*cos(2*pi/5+bias));
        vz_r_global2 = -2.0*(x2.p(3)-0.9);

        vx_r_global3 = -2.0*(x3.p(1)-1.5*sin(4*pi/5+bias));
        vy_r_global3 = -2.0*(x3.p(2)-1.5*cos(4*pi/5+bias));
        vz_r_global3 = -2.0*(x3.p(3)-0.9);

        vx_r_global4 = -2.0*(x4.p(1)-1.5*sin(6*pi/5+bias));
        vy_r_global4 = -2.0*(x4.p(2)-1.5*cos(6*pi/5+bias));
        vz_r_global4 = -2.0*(x4.p(3)-0.9);

        vx_r_global5 = -2.0*(x5.p(1)-1.5*sin(8*pi/5+bias));
        vy_r_global5 = -2.0*(x5.p(2)-1.5*cos(8*pi/5+bias));
        vz_r_global5 = -2.0*(x5.p(3)-0.9);
        t_0 = toc(main_begin);
    elseif(instruct  ==  2)
        t_now-t_0
        vx_r_global1 = -2.0*(x1.p(1)-1.5*sin(0+(t_now-t_0)*1*pi/10));
        vy_r_global1 = -2.0*(x1.p(2)-1.5*cos(0+(t_now-t_0)*1*pi/10));
        vz_r_global1 = -2.0*(x1.p(3)-(0.9+0.3*sin(t_now*2*pi/5)));

        vx_r_global2 = -2.0*(x2.p(1)-1.5*sin(2*pi/5+(t_now-t_0)*1*pi/10));
        vy_r_global2 = -2.0*(x2.p(2)-1.5*cos(2*pi/5+(t_now-t_0)*1*pi/10));
        vz_r_global2 = -2.0*(x2.p(3)-(0.9+0.3*sin(t_now*2*pi/5)));

        vx_r_global3 = -2.0*(x3.p(1)-1.5*sin(4*pi/5+(t_now-t_0)*1*pi/10));
        vy_r_global3 = -2.0*(x3.p(2)-1.5*cos(4*pi/5+(t_now-t_0)*1*pi/10));
        vz_r_global3 = -2.0*(x3.p(3)-(0.9+0.3*sin(t_now*2*pi/5)));

        vx_r_global4 = -2.0*(x4.p(1)-1.5*sin(6*pi/5+(t_now-t_0)*1*pi/10));
        vy_r_global4 = -2.0*(x4.p(2)-1.5*cos(6*pi/5+(t_now-t_0)*1*pi/10));
        vz_r_global4 = -2.0*(x4.p(3)-(0.9+0.3*sin(t_now*2*pi/5)));

        vx_r_global5 = -2.0*(x5.p(1)-1.5*sin(8*pi/5+(t_now-t_0)*1*pi/10));
        vy_r_global5 = -2.0*(x5.p(2)-1.5*cos(8*pi/5+(t_now-t_0)*1*pi/10));
        vz_r_global5 = -2.0*(x5.p(3)-(0.9+0.3*sin(t_now*2*pi/5)));
    elseif(instruct  ==  3)
        x_global = 1.5*sin((t_now-t_0)*1*pi/10);
        y_global = 1.5*cos((t_now-t_0)*1*pi/10);
        vx_r_global1 = -2.0*(x1.p(1)-0.3*sin(0) - x_global);
        vy_r_global1 = -2.0*(x1.p(2)-0.3*cos(0) - y_global);
        vz_r_global1 = -2.0*(x1.p(3)-0.9);

        vx_r_global2 = -2.0*(x2.p(1)-0.3*sin(2*pi/5) - x_global);
        vy_r_global2 = -2.0*(x2.p(2)-0.3*cos(2*pi/5) - y_global);
        vz_r_global2 = -2.0*(x2.p(3)-0.9);

        vx_r_global3 = -2.0*(x3.p(1)-0.3*sin(4*pi/5) - x_global);
        vy_r_global3 = -2.0*(x3.p(2)-0.3*cos(4*pi/5) - y_global);
        vz_r_global3 = -2.0*(x3.p(3)-0.9);

        vx_r_global4 = -2.0*(x4.p(1)-0.3*sin(6*pi/5) - x_global);
        vy_r_global4 = -2.0*(x4.p(2)-0.3*cos(6*pi/5) - y_global);
        vz_r_global4 = -2.0*(x4.p(3)-0.9);

        vx_r_global5 = -2.0*(x5.p(1)-0.3*sin(8*pi/5) - x_global);
        vy_r_global5 = -2.0*(x5.p(2)-0.3*cos(8*pi/5) - y_global);
        vz_r_global5 = -2.0*(x5.p(3)-0.9);
    elseif(instruct  ==  4)
        bias = 3.0*pi/4;
        vx_r_global1 = -2.0*(x1.p(1)-1.5*sin(0+bias));
        vy_r_global1 = -2.0*(x1.p(2)-1.5*cos(0+bias));
        vz_r_global1 = -2.0*(x1.p(3)-0.9);

        vx_r_global2 = -2.0*(x2.p(1)-1.5*sin(2*pi/5+bias));
        vy_r_global2 = -2.0*(x2.p(2)-1.5*cos(2*pi/5+bias));
        vz_r_global2 = -2.0*(x2.p(3)-0.9);

        vx_r_global3 = -2.0*(x3.p(1)-1.5*sin(4*pi/5+bias));
        vy_r_global3 = -2.0*(x3.p(2)-1.5*cos(4*pi/5+bias));
        vz_r_global3 = -2.0*(x3.p(3)-0.9);

        vx_r_global4 = -2.0*(x4.p(1)-1.5*sin(6*pi/5+bias));
        vy_r_global4 = -2.0*(x4.p(2)-1.5*cos(6*pi/5+bias));
        vz_r_global4 = -2.0*(x4.p(3)-0.9);

        vx_r_global5 = -2.0*(x5.p(1)-1.5*sin(8*pi/5+bias));
        vy_r_global5 = -2.0*(x5.p(2)-1.5*cos(8*pi/5+bias));
        vz_r_global5 = -2.0*(x5.p(3)-0.9);
    end

    % elseif(run_state == 12)
    %     if(cmd.X == true)
    %         instruct  =  1;         % 1 复位
    %     elseif(cmd.Y == true)
    %         instruct  =  2;         % 2 圆周运动
    %     elseif(cmd.B == true)
    %         instruct  =  3;         % 3 直线旋转
    %     elseif(cmd.A == true)
    %         instruct  =  5;         % 5 冒泡换位
    %     end
    %此处调用编队函数

elseif(run_state == 15)
    if(cmd.X == true)	 		     % 2
        control_state = 2 ;
        fprintf('手柄控制2号机.\n');
    elseif(cmd.Y == true)	         % 3
        control_state = 3 ;
        fprintf('手柄控制3号机.\n');
    elseif(cmd.B == true)	         % 4
        control_state = 4 ;
        fprintf('手柄控制4号机.\n');
    elseif(cmd.A == true)	         % 5
        control_state = 5 ;
        fprintf('手柄控制5号机.\n');
    elseif(cmd.LB == true)	         % 1
        control_state = 1 ;
        fprintf('手柄控制1号机.\n');
    end

    if(control_state == 1)
        v_ctrl1.roll_in     = cmd.roll*100;
        v_ctrl1.pitch_in    = cmd.pitch*100;
        v_ctrl1.throttle_in = cmd.throttle*100;
        v_ctrl1.yaw_in      = cmd.yaw*100;
    elseif(control_state == 2)
        v_ctrl2.roll_in     = cmd.roll*100;
        v_ctrl2.pitch_in    = cmd.pitch*100;
        v_ctrl2.throttle_in = cmd.throttle*100;
        v_ctrl2.yaw_in      = cmd.yaw*100;
    elseif(control_state == 3)
        v_ctrl3.roll_in     = cmd.roll*100;
        v_ctrl3.pitch_in    = cmd.pitch*100;
        v_ctrl3.throttle_in = cmd.throttle*100;
        v_ctrl3.yaw_in      = cmd.yaw*100;
    elseif(control_state == 4)
        v_ctrl4.roll_in     = cmd.roll*100;
        v_ctrl4.pitch_in    = cmd.pitch*100;
        v_ctrl4.throttle_in = cmd.throttle*100;
        v_ctrl4.yaw_in      = cmd.yaw*100;
    elseif(control_state == 5)
        v_ctrl5.roll_in     = cmd.roll*100;
        v_ctrl5.pitch_in    = cmd.pitch*100;
        v_ctrl5.throttle_in = cmd.throttle*100;
        v_ctrl5.yaw_in      = cmd.yaw*100;
    end

    % elseif(run_state == 26)
    %此处调用追逐函数

elseif(run_state == 99)
    v_ctrl1.roll_in     = 0;
    v_ctrl1.pitch_in    = 0;
    v_ctrl1.throttle_in = 0;
    v_ctrl1.yaw_in      = 0;

    v_ctrl2.roll_in     = 0;
    v_ctrl2.pitch_in    = 0;
    v_ctrl2.throttle_in = 0;
    v_ctrl2.yaw_in      = 0;

    v_ctrl3.roll_in     = 0;
    v_ctrl3.pitch_in    = 0;
    v_ctrl3.throttle_in = 0;
    v_ctrl3.yaw_in      = 0;
    v_ctrl4.roll_in     = 0;
    v_ctrl4.pitch_in    = 0;
    v_ctrl4.throttle_in = 0;
    v_ctrl4.yaw_in      = 0;
    v_ctrl5.roll_in     = 0;
    v_ctrl5.pitch_in    = 0;
    v_ctrl5.throttle_in = 0;
    v_ctrl5.yaw_in      = 0;

end



%% 安全滤波--每一架飞机
%{
           ********************************智能单体安全滤波器--一阶积分器模型******************************
          调用函数： [A_fea, b_fea, u_safe] = safety_filter(agent_index, pos_all, u_aim)
          依次传入以下数据：
          1、agent_index：第i架需要安全滤波的飞机
          2、pos_all：所有智能体的位置--列向量表示
          3、u_aim：智能单体的标称控制指令--列向量表示  vx vy vz
%}
ith_agent_1 = 1;
u_aim_1     = [vx_r_global1;vy_r_global1;vz_r_global1];
[A_fea_1, b_fea_1, u_safe_1] = safety_filter(ith_agent_1, p, u_aim_1);

ith_agent_2 = 2;
u_aim_2     = [vx_r_global2;vy_r_global2;vz_r_global2];
[A_fea_2, b_fea_2, u_safe_2] = safety_filter(ith_agent_2, p, u_aim_2);

ith_agent_3 = 3;
u_aim_3   = [vx_r_global3;vy_r_global3;vz_r_global3];
[A_fea_3, b_fea_3, u_safe_3] = safety_filter(ith_agent_3, p, u_aim_3);

ith_agent_4 = 4;
u_aim_4     = [vx_r_global4;vy_r_global4;vz_r_global4];
[A_fea_4, b_fea_4, u_safe_4] = safety_filter(ith_agent_4, p, u_aim_4);

ith_agent_5 = 5;
u_aim_5   = [vx_r_global5;vy_r_global5;vz_r_global5];
[A_fea_5, b_fea_5, u_safe_5] = safety_filter(ith_agent_5, p, u_aim_5);


%% 将安全滤波器输出的指令转换成--每一架飞机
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

% % 不加安全
% v_ctrl1 = velocity_controller_run(v_ctrl1, ctrl_period,  ...
%         vx_r_global1, vy_r_global1, vz_r_global1, 0, ...
%         x1.v(1), x1.v(2), x1.v(3), x1.angle(3));
% v_ctrl2 = velocity_controller_run(v_ctrl2, ctrl_period,  ...
%         vx_r_global2, vy_r_global2, vz_r_global2, 0, ...
%         x2.v(1), x2.v(2), x2.v(3), x2.angle(3));
% v_ctrl3 = velocity_controller_run(v_ctrl3, ctrl_period,  ...
%         vx_r_global3, vy_r_global3, vz_r_global3, 0, ...
%         x3.v(1), x3.v(2), x3.v(3), x3.angle(3));
% v_ctrl4 = velocity_controller_run(v_ctrl4, ctrl_period,  ...
%         vx_r_global4, vy_r_global4, vz_r_global4, 0, ...
%         x4.v(1), x4.v(2), x4.v(3), x4.angle(3));
% v_ctrl5 = velocity_controller_run(v_ctrl5, ctrl_period,  ...
%         vx_r_global5, vy_r_global5, vz_r_global5, 0, ...
%         x5.v(1), x5.v(2), x5.v(3), x5.angle(3));


%% 限幅速度指令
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


% 发送指令
if(run_state == 1)
    % 起飞
    write(tello.udp_command, uint8('takeoff'), tello1_ip, tello.command_port);
    write(tello.udp_command, uint8('takeoff'), tello2_ip, tello.command_port);
    write(tello.udp_command, uint8('takeoff'), tello3_ip, tello.command_port);
    write(tello.udp_command, uint8('takeoff'), tello4_ip, tello.command_port);
    write(tello.udp_command, uint8('takeoff'), tello5_ip, tello.command_port);
elseif(run_state == 0)
    % 降落
    write(tello.udp_command, uint8('land'), tello1_ip, tello.command_port);
    write(tello.udp_command, uint8('land'), tello2_ip, tello.command_port);
    write(tello.udp_command, uint8('land'), tello3_ip, tello.command_port);
    write(tello.udp_command, uint8('land'), tello4_ip, tello.command_port);
    write(tello.udp_command, uint8('land'), tello5_ip, tello.command_port);
else
    % 正常控制
    send_tello_rccontrol(tello, tello1_ip, v_ctrl1);
    send_tello_rccontrol(tello, tello2_ip, v_ctrl2);
    send_tello_rccontrol(tello, tello3_ip, v_ctrl3);
    send_tello_rccontrol(tello, tello4_ip, v_ctrl4);
    send_tello_rccontrol(tello, tello5_ip, v_ctrl5);
end


if(isempty(record_x))
    record_x = x1;
    record_u = v_ctrl1;
else
    record_x(record_cnt) = x1;
    record_u(record_cnt) = v_ctrl1;
end


end


function send_tello_rccontrol(tello,ip, u)
cmd = sprintf('rc %d %d %d %d', u.roll_in, u.pitch_in, u.throttle_in, u.yaw_in);
write(tello.udp_command, uint8(cmd), ip, tello.command_port);
end

function value = clamp100(value)
value = max(-100, min(100, round(value)));
end