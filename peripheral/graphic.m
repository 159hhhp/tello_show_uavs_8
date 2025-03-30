function h = graphic(h, x, v_ctrl, run_state, t_now)
if(isempty(h))
    figure(1); hold on;
    subplot(4, 1, 1);
    h.roll_set = animatedline('LineStyle', '--'); ylabel('roll & vy');
    h.vy = animatedline('LineStyle', '-');
    
    subplot(4, 1, 2);
    h.pitch_set = animatedline('LineStyle', '--'); ylabel('pitch & vx');
    h.vx = animatedline('LineStyle', '-');
    
    subplot(4, 1, 3);
    h.throttle = animatedline('LineStyle', '--'); ylabel('throttle & vz');
    h.vz = animatedline('LineStyle', '-');
    
    subplot(4, 1, 4);
    h.yaw_set = animatedline('LineStyle', '--'); ylabel('yaw & vyaw');
    h.v_yaw = animatedline('LineStyle', '-');
    
    
    figure(2); hold on; axis equal; view(3);
    h.fig2_p_traj   = animatedline('LineStyle', '-'); 
    h.fig2_dir_data = [[1; 0; 0], [-0.5; 0.5; 0], [-0.5; -0.5; 0], [1; 0; 0]]*0.1;
    h.fig2_p        = plot3(h.fig2_dir_data(1,:), h.fig2_dir_data(2,:), h.fig2_dir_data(3,:), 'linestyle', '-', 'markersize', 10, 'marker', '.');
    xlabel('x');
    ylabel('y');
    zlabel('z');
else

    addpoints(h.fig2_p_traj, x.p(1), x.p(2), x.p(3));
    dir = quatrotate(quatinv(x.q'), h.fig2_dir_data');
    h.fig2_p.XData = x.p(1) + dir(:, 1);
    h.fig2_p.YData = x.p(2) + dir(:, 2);
    h.fig2_p.ZData = x.p(3) + dir(:, 3);
    addpoints(h.fig2_p_traj, x.p(1), x.p(2), x.p(3));

    if(run_state ~= 0)
        addpoints(h.roll_set,  t_now, v_ctrl.roll_in/100);
        addpoints(h.vy,        t_now, x.v(2));
        addpoints(h.pitch_set, t_now, v_ctrl.pitch_in/100);
        addpoints(h.vx,        t_now, x.v(1));
        addpoints(h.throttle,  t_now, v_ctrl.throttle_in/100);
        addpoints(h.vz,        t_now, x.v(3));
        addpoints(h.yaw_set,   t_now, v_ctrl.yaw_in/100);
        addpoints(h.v_yaw,     t_now, x.angle_v(3));
%         drawnow limitrate;
    end
    

end

end