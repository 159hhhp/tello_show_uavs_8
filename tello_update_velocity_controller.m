function tello_s = tello_update_velocity_controller(tello_s, u_safe)
for i = 1:length(tello_s)
    tello_s(i).u_safe = u_safe(:, i);
    tello_s(i).v_ctrl = velocity_controller_run( ...
        tello_s(i).v_ctrl, tello_s(i).ctrl_period,  ...
        u_safe(1, i), u_safe(2, i), u_safe(3, i), 0, ...
        tello_s(i).info.v(1), tello_s(i).info.v(2), tello_s(i).info.v(3), ...
        tello_s(i).info.angle(3));


    tello_s(i).v_ctrl.roll_in     = clamp100(tello_s(i).v_ctrl.roll_in);
    tello_s(i).v_ctrl.pitch_in    = clamp100(tello_s(i).v_ctrl.pitch_in);
    tello_s(i).v_ctrl.throttle_in = clamp100(tello_s(i).v_ctrl.throttle_in);
    tello_s(i).v_ctrl.yaw_in      = clamp100(tello_s(i).v_ctrl.yaw_in);
end
end

function value = clamp100(value)
value = max(-100, min(100, round(value)));
end