%{
    给定目标位置和速度角，计算实现跟车或超越所需速度给定值
%}
function [vx, vy, vz, p_r, p_ctrl] = position_controller_run(p_ctrl, dt, x_target, y_target, z_target, v_theta, ...
    x_uav, y_uav, z_uav, diatance, model_flag)
% model_flag ： 跟车（-1），超越（1）
x_r = x_target + model_flag*diatance*cos(v_theta);
y_r = y_target + model_flag*diatance*sin(v_theta);
% if norm(x_target-x_uav, y_target-y_uav) < 0.5
%     z_r = z_target +0.5;
% else
%     z_r = z_target;
% end
z_r = z_target;
p_r = [x_r;y_r;z_r];
[p_ctrl.vx, p_ctrl.x_pid] = position_pid_run(p_ctrl.x_pid, x_r, x_uav, dt);
[p_ctrl.vy, p_ctrl.y_pid] = position_pid_run(p_ctrl.y_pid, y_r, y_uav, dt);
[p_ctrl.vz, p_ctrl.z_pid] = position_pid_run(p_ctrl.z_pid, z_r, z_uav, dt);
vx = p_ctrl.vx;
vy = p_ctrl.vy;
vz = p_ctrl.vz;

vx = -3.0*(x_uav - x_r);
vy = -3.0*(y_uav - y_r);
vz = -3.0*(z_uav - 1.2);
end
