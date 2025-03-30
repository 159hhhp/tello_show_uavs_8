%{
k_p： 比例项系数，1*1实数
k_i： 积分项系数，1*1实数
k_d： 微分项系数，1*1实数
output_bound：输出的上下界，2*1的数组
int_bound：   积分项上下界，2*1的数组
%}
function pid = position_pid_init(k_p, k_i, k_d, output_bound, int_bound)
pid.err_last = 0;
pid.err_i    = 0;
pid.k_p = k_p;
pid.k_i = k_i;
pid.k_d = k_d;
pid.output_bound = output_bound;
pid.int_bound    = int_bound;
end