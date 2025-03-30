%{
    给定速度设定值、反馈值，计算速度设定值
%}
function v_ctrl = velocity_controller_run(v_ctrl, T, vx_r_global, vy_r_global, vz_r_global, yaw_ref, ...
    vx_global, vy_global, vz_global, yaw)

% 将全局坐标系系下的速度设定值、速度转换到机体坐标系下
vx_r_uav =  cos(yaw)*vx_r_global + sin(yaw)*vy_r_global;
vy_r_uav = -sin(yaw)*vx_r_global + cos(yaw)*vy_r_global;
vx_uav   =  cos(yaw)*vx_global + sin(yaw)*vy_global;
vy_uav   = -sin(yaw)*vx_global + cos(yaw)*vy_global;

% 机体的pitch轴，对应机体x轴的速度
[v_ctrl.pitch_in   , v_ctrl.x_pid] = pid_run(v_ctrl.x_pid, vx_r_uav, vx_uav, T, false);          % pitch
[v_ctrl.roll_in    , v_ctrl.y_pid] = pid_run(v_ctrl.y_pid, vy_r_uav, vy_uav, T, false);          % roll
[v_ctrl.throttle_in, v_ctrl.z_pid] = pid_run(v_ctrl.z_pid, vz_r_global, vz_global, T, false);    % height
[v_ctrl.yaw_in     , v_ctrl.a_pid] = pid_run(v_ctrl.a_pid, yaw_ref, yaw, T, true);               % yaw
end
