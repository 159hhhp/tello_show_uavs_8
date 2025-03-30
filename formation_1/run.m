clear all; clc;close all;
% 无人机数量（除draw外，函数中直接指定了num_planes=5）
x.num_planes = 5;


% 指令选择
x.instruct  =  5;
x.instruct_num  =  0; % 指令5，6重复调用时使用，代表第几次调用指令

% 1 复位：初始化五架飞机到圆周上，在执行其他动作前可以先复位
% 2 圆周运动：五架飞机沿着半径为1的圆旋转。
% 3 直线旋转：五架飞机先排成一条直线
%%%%%%%% 命令4需要先调用命令3！！%%%%%%%%%
% 4 排成一排后绕中心飞机旋转（半径为1.5）
% 5 整体进位：五架飞机按多边形轨迹，移动到前一架飞机的复位初始位置
% 6 依次换位：1号飞机与下一架飞机换位（实际运行需要安全控制器）
% 7 圆周上下浮动运动：五架飞机沿着半径为1的圆旋转的同时，Z轴以正弦规律上下浮动


% 初始化飞机位置和速度
x.p = zeros(x.num_planes, 3);
u.v = ones(x.num_planes, 3);


% 仿真用，随机生成初始位置的飞机
initial_positions = rand(x.num_planes, 3) * 2;
x.p =initial_positions;


t = 0;

while true

    u   = formation_controller(x, t);
    % 设计一整段动作仿真：
    if     t<=3
        x.instruct = 1;
    elseif t<=8 
        x.instruct = 2;
    elseif t<=18
        x.instruct = 7;
    elseif t<=23 
        x.instruct = 2;
    elseif t<=26
        x.instruct = 3;
    elseif t<=36
        x.instruct = 4;
    elseif t<=38
        x.instruct = 1;
    elseif t<=41
        x.instruct_num = 1;
        x.instruct = 5;
    elseif t<=44
        x.instruct_num = 2;
        x.instruct = 5;    
    elseif t<=47
        x.instruct_num = 3;
        x.instruct = 5;
    elseif t<=50
        x.instruct_num = 4;
        x.instruct = 5;
    elseif t<=52
        x.instruct_num = 0;
        x.instruct = 1;
    elseif t<=56
        x.instruct_num = 1;
        x.instruct = 6;
    elseif t<=61
        x.instruct_num = 2;
        x.instruct = 6;
    elseif t<=66
        x.instruct_num = 3;
        x.instruct = 6;
    elseif t<=71
        x.instruct_num = 4;
        x.instruct = 6; 
    elseif t<=76
        x.instruct_num = 5;
        x.instruct = 6;
    elseif t<=79
        x.instruct_num = 0;
        x.instict = 1;
    end
    
    % 一阶积分器对象
    x.p = x.p + u.v * 0.05;
    
    
    draw(x.p, x.num_planes);
    t = t + 0.05;
end

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%

function u = formation_controller(x, t)


if x.instruct ==1
    % 指令1：使无人机复位到初始位置（五边形,高度为1.5）
     u.v = fix_drone_positions(x.p);

elseif x.instruct == 2
    % 指令2：使无人机绕圆形转动(高度为1.5)
    u.instruct2_time = 10;% 旋转一圈所需时间
    u.v = cir_f(x.p, u.instruct2_time);
    
elseif x.instruct == 3
    % 指令3,先排成一排
    u.v = row_rotation1(x.p);
    
elseif x.instruct == 4
    % 指令4,先调用指令3！先排成一排然后绕中心飞机旋转
    u.instruct4_time = 10;% 旋转一圈所需时间
    u.v = row_rotation2(x.p,u.instruct4_time);

elseif x.instruct == 5
    % 指令5 延五边形轨迹交换到下个位置
    i= x.instruct_num;
    u.v = Sequential_exchange(x.p,i);


elseif x.instruct == 6
    % 指令6 1号飞机与下一飞机交换位置
    i = x.instruct_num;
    u.v = exchange_2(x.p, i);

elseif x.instruct == 7
    % 指令7：使无人机绕圆形转动(高度随旋转绕z=1.5上下浮动)
    u.instruct7_time = 10;% 旋转一圈所需时间
    u.v = cir_f2(x.p,u.instruct7_time);   
    
    
end
end


