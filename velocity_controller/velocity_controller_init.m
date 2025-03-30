%{
    初始化速度控制器
%}
function v_ctrl = velocity_controller_init()
% 2024.03.28
% k_p = 0.8;
% k_i = 0.5;
% k_d = 0.3;

% % 2024.03.30
% k_p = 0.4;
% k_i = 0.1;
% k_d = 0.1;
% 
% v_ctrl.x_pid = pid_init( 204.2*k_p,  243.9*k_i,  41.42*k_d, [-100; 100], [-30; 30]);
% v_ctrl.y_pid = pid_init(-235.9*k_p, -247.3*k_i, -56.24*k_d, [-100; 100], [-30; 30]);
% v_ctrl.z_pid = pid_init( 47.63*k_p,  235.8*k_i,  2.405*k_d, [-100; 100], [-30; 30]);
% v_ctrl.a_pid = pid_init(-65.91*k_p,    0.0*k_i,    0.0*k_d, [-100; 100], [-30; 30]);
% v_ctrl.roll_in     = 0;
% v_ctrl.pitch_in    = 0; 
% v_ctrl.throttle_in = 0;
% v_ctrl.yaw_in      = 0;


% 2024.03.30 ver 2.0
% k_p = 0.4;
% k_i = 0.1;
% k_d = 0.1;
% 
% v_ctrl.x_pid = pid_init( 204.2*k_p,  243.9*k_i,  41.42*k_d, [-100; 100], [-15; 15]);
% v_ctrl.y_pid = pid_init(-235.9*k_p, -247.3*k_i, -56.24*k_d, [-100; 100], [-15; 15]);
% v_ctrl.z_pid = pid_init( 47.63*k_p,  235.8*k_i,  2.405*k_d, [-100; 100], [-15; 15]);
% v_ctrl.a_pid = pid_init(-90.00*k_p,    0.0*k_i,    0.0*k_d, [-100; 100], [-15; 15]);
% v_ctrl.roll_in     = 0;
% v_ctrl.pitch_in    = 0; 
% v_ctrl.throttle_in = 0;
% v_ctrl.yaw_in      = 0;

% 2024.04.01 ver 3.0
k_p = 0.5;
k_i = 0.2;
k_d = 0.1;

v_ctrl.x_pid = pid_init( 204.2*k_p,  243.9*k_i,  41.42*k_d, [-100; 100], [-10; 10]);
v_ctrl.y_pid = pid_init(-235.9*k_p, -247.3*k_i, -56.24*k_d, [-100; 100], [-10; 10]);
v_ctrl.z_pid = pid_init( 47.63*k_p,  235.8*k_i,  2.405*k_d, [-100; 100], [-10; 10]);
v_ctrl.a_pid = pid_init(-90.00*k_p,    0.0*k_i,    0.0*k_d, [-100; 100], [-10; 10]);
v_ctrl.roll_in     = 0;
v_ctrl.pitch_in    = 0; 
v_ctrl.throttle_in = 0;
v_ctrl.yaw_in      = 0;
end

