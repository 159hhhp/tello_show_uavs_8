%{
    初始化位置控制器
%}
function p_ctrl = position_controller_init()
k_p = 2.0;
k_i = 0.0;
k_d = 0.0;
p_ctrl.x_pid = position_pid_init(-k_p, k_i, k_d, [-1; 1], [-5; 5]);
p_ctrl.y_pid = position_pid_init(-k_p, k_i, k_d, [-1; 1], [-5; 5]);
p_ctrl.z_pid = position_pid_init(k_p, k_i, k_d, [-1; 1], [-5; 5]);
p_ctrl.vx = 0;
p_ctrl.vy = 0;
p_ctrl.vz = 0;
end

