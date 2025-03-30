if(run_state == 2)
    is_crash = true;
    safe_distance = 0.25;
    if(cmd.A == true)
        fprintf('对冲任务-复位阶段（按键）\n');
        instruct  =  1;         % 1 复位
    elseif(cmd.B == true)
        fprintf('对冲任务-换位阶段（按键）\n');
        instruct  =  2;         % 4 换位
    end

    R = 1.2;
    if(instruct  ==  1)
        fprintf('对冲任务-复位阶段（执行）\n');
        bias = 0.0;
        vx_r_global1 = -1.00*(x1.p(1)-R*sin(0+bias));
        vy_r_global1 = -1.00*(x1.p(2)-R*cos(0+bias));
        vz_r_global1 = -1.00*(x1.p(3)-0.9);
        vx_r_global2 = -1.00*(x2.p(1)-R*sin(2*pi/5+bias));
        vy_r_global2 = -1.00*(x2.p(2)-R*cos(2*pi/5+bias));
        vz_r_global2 = -1.00*(x2.p(3)-0.9);
        vx_r_global3 = -1.00*(x3.p(1)-R*sin(4*pi/5+bias));
        vy_r_global3 = -1.00*(x3.p(2)-R*cos(4*pi/5+bias));
        vz_r_global3 = -1.00*(x3.p(3)-0.9);
        vx_r_global4 = -1.00*(x4.p(1)-R*sin(6*pi/5+bias));
        vy_r_global4 = -1.00*(x4.p(2)-R*cos(6*pi/5+bias));
        vz_r_global4 = -1.00*(x4.p(3)-0.9);
        vx_r_global5 = -1.00*(x5.p(1)-R*sin(8*pi/5+bias));
        vy_r_global5 = -1.00*(x5.p(2)-R*cos(8*pi/5+bias));
        vz_r_global5 = -1.00*(x5.p(3)-0.9);

    elseif(instruct  ==  2)
        fprintf('对冲任务-换位阶段（执行）\n');
       
        bias = 4.0*pi/5;
        vx_r_global1 = -1.00*(x1.p(1)-R*sin(0+bias));
        vy_r_global1 = -1.00*(x1.p(2)-R*cos(0+bias));
        vz_r_global1 = -1.00*(x1.p(3)-0.9);
        vx_r_global2 = -1.00*(x2.p(1)-R*sin(2*pi/5+bias));
        vy_r_global2 = -1.00*(x2.p(2)-R*cos(2*pi/5+bias));
        vz_r_global2 = -1.00*(x2.p(3)-0.9);
        vx_r_global3 = -1.00*(x3.p(1)-R*sin(4*pi/5+bias));
        vy_r_global3 = -1.00*(x3.p(2)-R*cos(4*pi/5+bias));
        vz_r_global3 = -1.00*(x3.p(3)-0.9);
        vx_r_global4 = -1.00*(x4.p(1)-R*sin(6*pi/5+bias));
        vy_r_global4 = -1.00*(x4.p(2)-R*cos(6*pi/5+bias));
        vz_r_global4 = -1.00*(x4.p(3)-0.9);
        vx_r_global5 = -1.00*(x5.p(1)-R*sin(8*pi/5+bias));
        vy_r_global5 = -1.00*(x5.p(2)-R*cos(8*pi/5+bias));
        vz_r_global5 = -1.00*(x5.p(3)-0.9);
    end


elseif(run_state == 3)
    if(cmd.X == true)
        fprintf('编队任务-五边形公转（按键）\n');
        biandui  =  1;         % 1 五边形公转
        safe_distance = 0.25;
        t_0 = toc(main_begin);
    elseif(cmd.Y == true)
        fprintf('编队任务-变小队（按键）\n');
        biandui  =  2;         % 2 变小队
       safe_distance = 0.25;
    elseif(cmd.B == true)
        fprintf('编队任务-编队飞（按键）\n');
        biandui  =  3;         % 3 编队飞
        t_1 = toc(main_begin);
       safe_distance = 0.10;
    end
    
    if(biandui == 1)
        fprintf('编队任务-五边形公转（执行）:%f\n', t_now-t_0);
        vx_r_global1 = -2.0*(x1.p(1)-1.3*sin(0+(t_now-t_0)*2*pi/13));
        vy_r_global1 = -2.0*(x1.p(2)-1.3*cos(0+(t_now-t_0)*2*pi/13));
        vz_r_global1 = -2.0*(x1.p(3)-(0.9+0.3*sin((t_now-t_0)*2*pi/13)));

        vx_r_global2 = -2.0*(x2.p(1)-1.3*sin(2*pi/5+(t_now-t_0)*2*pi/13));
        vy_r_global2 = -2.0*(x2.p(2)-1.3*cos(2*pi/5+(t_now-t_0)*2*pi/13));
        vz_r_global2 = -2.0*(x2.p(3)-(0.9+0.3*sin((t_now-t_0)*2*pi/13)));

        vx_r_global3 = -2.0*(x3.p(1)-1.3*sin(4*pi/5+(t_now-t_0)*2*pi/13));
        vy_r_global3 = -2.0*(x3.p(2)-1.3*cos(4*pi/5+(t_now-t_0)*2*pi/13));
        vz_r_global3 = -2.0*(x3.p(3)-(0.9+0.3*sin((t_now-t_0)*2*pi/13)));

        vx_r_global4 = -2.0*(x4.p(1)-1.3*sin(6*pi/5+(t_now-t_0)*2*pi/13));
        vy_r_global4 = -2.0*(x4.p(2)-1.3*cos(6*pi/5+(t_now-t_0)*2*pi/13));
        vz_r_global4 = -2.0*(x4.p(3)-(0.9+0.3*sin((t_now-t_0)*2*pi/13)));

        vx_r_global5 = -2.0*(x5.p(1)-1.3*sin(8*pi/5+(t_now-t_0)*2*pi/13));
        vy_r_global5 = -2.0*(x5.p(2)-1.3*cos(8*pi/5+(t_now-t_0)*2*pi/13));
        vz_r_global5 = -2.0*(x5.p(3)-(0.9+0.3*sin((t_now-t_0)*2*pi/13)));
    elseif(biandui == 2)
        fprintf('编队任务-变小队（执行）\n');
        x_global = 0.5*sin(0*1*pi/10);
        y_global = 0.5*cos(0*1*pi/10);
        Rnei = 0.6;
        vx_r_global1 = -2.0*(x1.p(1)-Rnei*sin(0) - x_global);
        vy_r_global1 = -2.0*(x1.p(2)-Rnei*cos(0) - y_global);
        vz_r_global1 = -2.0*(x1.p(3)-0.9);

        vx_r_global2 = -2.0*(x2.p(1)-Rnei*sin(2*pi/5) - x_global);
        vy_r_global2 = -2.0*(x2.p(2)-Rnei*cos(2*pi/5) - y_global);
        vz_r_global2 = -2.0*(x2.p(3)-0.9);

        vx_r_global3 = -2.0*(x3.p(1)-Rnei*sin(4*pi/5) - x_global);
        vy_r_global3 = -2.0*(x3.p(2)-Rnei*cos(4*pi/5) - y_global);
        vz_r_global3 = -2.0*(x3.p(3)-0.9);

        vx_r_global4 = -2.0*(x4.p(1)-Rnei*sin(6*pi/5) - x_global);
        vy_r_global4 = -2.0*(x4.p(2)-Rnei*cos(6*pi/5) - y_global);
        vz_r_global4 = -2.0*(x4.p(3)-0.9);

        vx_r_global5 = -2.0*(x5.p(1)-Rnei*sin(8*pi/5) - x_global);
        vy_r_global5 = -2.0*(x5.p(2)-Rnei*cos(8*pi/5) - y_global);
        vz_r_global5 = -2.0*(x5.p(3)-0.9);

    elseif(biandui == 3)
        fprintf('编队任务-编队飞（执行）\n');
        x_global = 0.5*sin((t_now-t_1)*1*pi/10);
        y_global = 0.5*cos((t_now-t_1)*1*pi/10);
        Rnei = 0.6;
        vx_r_global1 = -2.0*(x1.p(1)-Rnei*sin(0) - x_global);
        vy_r_global1 = -2.0*(x1.p(2)-Rnei*cos(0) - y_global);
        vz_r_global1 = -2.0*(x1.p(3)-0.9);

        vx_r_global2 = -2.0*(x2.p(1)-Rnei*sin(2*pi/5) - x_global);
        vy_r_global2 = -2.0*(x2.p(2)-Rnei*cos(2*pi/5) - y_global);
        vz_r_global2 = -2.0*(x2.p(3)-0.9);

        vx_r_global3 = -2.0*(x3.p(1)-Rnei*sin(4*pi/5) - x_global);
        vy_r_global3 = -2.0*(x3.p(2)-Rnei*cos(4*pi/5) - y_global);
        vz_r_global3 = -2.0*(x3.p(3)-0.9);

        vx_r_global4 = -2.0*(x4.p(1)-Rnei*sin(6*pi/5) - x_global);
        vy_r_global4 = -2.0*(x4.p(2)-Rnei*cos(6*pi/5) - y_global);
        vz_r_global4 = -2.0*(x4.p(3)-0.9);

        vx_r_global5 = -2.0*(x5.p(1)-Rnei*sin(8*pi/5) - x_global);
        vy_r_global5 = -2.0*(x5.p(2)-Rnei*cos(8*pi/5) - y_global);
        vz_r_global5 = -2.0*(x5.p(3)-0.9);
    end
elseif(run_state == 4)
    safe_distance = 0.10;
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
        fprintf('手柄控制-1号（执行）\n');
        v_ctrl1.roll_in     = cmd.roll*100;
        v_ctrl1.pitch_in    = cmd.pitch*100;
        v_ctrl1.throttle_in = cmd.throttle*100;
        v_ctrl1.yaw_in      = cmd.yaw*100;
    elseif(control_state == 2)
        fprintf('手柄控制-2号（执行）\n');
        v_ctrl2.roll_in     = cmd.roll*100;
        v_ctrl2.pitch_in    = cmd.pitch*100;
        v_ctrl2.throttle_in = cmd.throttle*100;
        v_ctrl2.yaw_in      = cmd.yaw*100;
    elseif(control_state == 3)
        fprintf('手柄控制-3号（执行）\n');
        v_ctrl3.roll_in     = cmd.roll*100;
        v_ctrl3.pitch_in    = cmd.pitch*100;
        v_ctrl3.throttle_in = cmd.throttle*100;
        v_ctrl3.yaw_in      = cmd.yaw*100;
    elseif(control_state == 4)
        fprintf('手柄控制-4号（执行）\n');
        v_ctrl4.roll_in     = cmd.roll*100;
        v_ctrl4.pitch_in    = cmd.pitch*100;
        v_ctrl4.throttle_in = cmd.throttle*100;
        v_ctrl4.yaw_in      = cmd.yaw*100;
    elseif(control_state == 5)
        fprintf('手柄控制-5号（执行）\n');
        v_ctrl5.roll_in     = cmd.roll*100;
        v_ctrl5.pitch_in    = cmd.pitch*100;
        v_ctrl5.throttle_in = cmd.throttle*100;
        v_ctrl5.yaw_in      = cmd.yaw*100;
    end

elseif(run_state == 5)   %此处调用追逐函数
    if(cmd.Y == true)
        fprintf('追逐控制-定位（按键）\n');
        chase_state = 1;
        safe_distance = 0.25;
    elseif(cmd.B == true)
        chase_state = 2;
        safe_distance = 0.10;
        t_2 = toc(main_begin);
        fprintf('追逐控制-追击（按键）\n');
    elseif(cmd.A == true)
        chase_state = 3;
        safe_distance = 0.10;
    end

    if(chase_state == 1)
        fprintf('追逐控制-定位（执行）\n');
        vx_r_global1 = -2.0*(x1.p(1)-1.5);
        vy_r_global1 = -2.0*(x1.p(2)-1.5);
        vz_r_global1 = -2.0*(x1.p(3)-0.9);

        vx_r_global2 = -2.0*(x2.p(1)-1.5);
        vy_r_global2 = -2.0*(x2.p(2)+0);
        vz_r_global2 = -2.0*(x2.p(3)-0.9);

        vx_r_global3 = -2.0*(x3.p(1)-1.5);
        vy_r_global3 = -2.0*(x3.p(2)+1.5);
        vz_r_global3 = -2.0*(x3.p(3)-0.9);

        vx_r_global4 = -2.0*(x4.p(1)-1.4);
        vy_r_global4 = -2.0*(x4.p(2)+0.75);
        vz_r_global4 = -2.0*(x4.p(3)-0.9);

        vx_r_global5 = -2.0*(x5.p(1)-1.4);
        vy_r_global5 = -2.0*(x5.p(2)-0.75);
        vz_r_global5 = -2.0*(x5.p(3)-0.9);
    elseif(chase_state == 2)
        fprintf('追逐控制-追击（执行）\n');
        %{
         v_uav = follow (p_ctrl, dt, x_target, y_target, z_target, v_theta, x_uav, y_uav, z_uav, distance) % 一架飞机追   
                
         [v_uav1, v_uav2] = surround (p_ctrl_, p_ctrl_2, dt, x_target, y_target, z_target, v_theta, ...
                                                               x_uav1, y_uav1, z_uav1, x_uav2, y_uav2, z_uav2, distance)  %  两架飞机包围

         % 编号 index_4 index_5 的为飞机为蓝机，index5被一架飞机跟踪  index_4被两架飞机包围
         % 编号index_1 index_2  index_3 为红机，分别执行跟踪和包围蓝机的任务   
        %}

        vx_r_global4 = -2.0*(x4.p(1)+1.4);
        vy_r_global4 = -2.0*(x4.p(2)+0.75);
        vz_r_global4 = -2.0*(x4.p(3)-0.9);
        vx_r_global4 = max(-0.5, min(0.5, round(vx_r_global4)));

        vx_r_global5 = -2.0*(x5.p(1)+1.4);
        vy_r_global5 = -2.0*(x5.p(2)-0.75);
        vz_r_global5 = -2.0*(x5.p(3)-0.9);
        vx_r_global5 = max(-0.5, min(0.5, round(vx_r_global5)));

        if(t_now-t_2 > 3)
            % 1 跟踪 5
            fprintf('追逐控制-追击第2步（执行）\n');
            follow_distance = 0.5;
            follow_v_theta = atan2(x5.v(2), x5.v(1));   % 被跟踪目标的速度方向的弧度  atan2(vy,vx)
            [follow_v, p_r_uav1, follow_p_ctrl_1] = follow(follow_p_ctrl_1, ctrl_period, x5.p(1), x5.p(2), x5.p(3), follow_v_theta, x1.p(1),x1.p(2), x1.p(3), follow_distance);
            v_ctrl1 = velocity_controller_run(v_ctrl1, ctrl_period,  ...
                follow_v(1), follow_v(2), follow_v(3), 0, ...
                x1.v(1), x1.v(2), x1.v(3), x1.angle(3));

            % 2 3包围 4
            surround_distance = 0.5;
            surround_v_theta = atan2(x4.v(2), x4.v(1));   % 被跟踪目标的速度方向的弧度  atan2(vy,vx)
            [surround_v_1, surround_v_2, p_r_uav2, p_r_uav3, surround_p_ctrl_1, surround_p_ctrl_2] = surround(surround_p_ctrl_1, surround_p_ctrl_2, ctrl_period, x4.p(1), x4.p(2), x4.p(3), surround_v_theta, x2.p(1),x2.p(2), x2.p(3), x3.p(1),x3.p(2), x3.p(3), surround_distance);
            v_ctrl2 = velocity_controller_run(v_ctrl2, ctrl_period,  ...
                surround_v_1(1), surround_v_1(2), surround_v_1(3), 0, ...
                x2.v(1), x2.v(2), x2.v(3), x2.angle(3));
            v_ctrl3 = velocity_controller_run(v_ctrl3, ctrl_period,  ...
                surround_v_2(1), surround_v_2(2), surround_v_2(3), 0, ...
                x3.v(1), x3.v(2), x3.v(3), x3.angle(3));
%         vx_r_global1 = -2.0*(x1.p(1)-x5.p(1)-0.35);
%         vy_r_global1 = -2.0*(x1.p(2)-x5.p(2));
%         vz_r_global1 = -2.0*(x1.p(3)-x5.p(3));
%         vx_r_global2 = -2.0*(x2.p(1)-x4.p(1)-0.35);
%         vy_r_global2 = -2.0*(x2.p(2)-x4.p(2));
%         vz_r_global2 = -2.0*(x2.p(3)-x4.p(3));
%         vx_r_global3 = -2.0*(x3.p(1)-x4.p(1)+0.7);
%         vy_r_global3 = -2.0*(x3.p(2)-x4.p(2));
%         vz_r_global3 = -2.0*(x3.p(3)-x4.p(3));


        end
    elseif(chase_state == 3)
        vx_r_global4 = -2.0*(x4.p(1)+1.4);
        vy_r_global4 = -2.0*(x4.p(2)+0.75);
        vz_r_global4 = -2.0*(x4.p(3)-0.9);
        vx_r_global4 = max(-0.5, min(0.5, round(vx_r_global4)));
        vx_r_global5 = -2.0*(x5.p(1)+1.4);
        vy_r_global5 = -2.0*(x5.p(2)-0.75);
        vz_r_global5 = -2.0*(x5.p(3)-0.9);
        vx_r_global5 = max(-0.5, min(0.5, round(vx_r_global5)));
        vx_r_global1 = -2.0*(x1.p(1)-x5.p(1)-0.35);
        vy_r_global1 = -2.0*(x1.p(2)-x5.p(2));
        vz_r_global1 = -2.0*(x1.p(3)-x5.p(3));
        vx_r_global2 = -2.0*(x2.p(1)-x4.p(1)-0.35);
        vy_r_global2 = -2.0*(x2.p(2)-x4.p(2));
        vz_r_global2 = -2.0*(x2.p(3)-x4.p(3));
        vx_r_global3 = -2.0*(x3.p(1)-x4.p(1)+0.35);
        vy_r_global3 = -2.0*(x3.p(2)-x4.p(2));
        vz_r_global3 = -2.0*(x3.p(3)-x4.p(3));
    end
end