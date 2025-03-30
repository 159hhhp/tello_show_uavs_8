%{
pid： pid参数的结构体
y_r： 设定值
y_o： 输出值
T：   时间间隔
%}
function [u_item, pid] = pid_run(pid, y_r, y_o, T, is_angle)
% 误差
if(is_angle)
    err   = atan2(sin(y_r - y_o), cos(y_r - y_o));
else
    err   = y_r - y_o;
end


% 比例项
p_item = pid.k_p*err;

% 积分项及其限幅
pid.err_i = pid.err_i + err*T;
i_item    = pid.k_i*pid.err_i;
i_item    = min(max(i_item, pid.int_bound(1)), pid.int_bound(2));

% 微分项
err_d = (err - pid.err_last) / T;
d_item = pid.k_d*err_d;

% pid控制器的输出及其限幅
u_item = p_item + i_item + d_item;
u_item = min(max(u_item, pid.output_bound(1)), pid.output_bound(2));
pid.out = u_item;
% 记录本次误差
pid.err_last = err;
end