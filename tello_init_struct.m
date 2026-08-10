function tello_s = tello_init_struct(ip, fTimestamp, ctrl_period)

tello_s.ip     = ip;

% 初始化速度控制器
tello_s.v_ctrl = velocity_controller_init();

% 安全相关
tello_s.u_safe = zeros(3,1);

tello_s.p_ref  = zeros(3,1);


tello_s.safe_distance = 0.3;
tello_s.ctrl_period   = ctrl_period;
tello_s.info = plant_info([], zeros(3, 1), [1; zeros(3, 1)], fTimestamp, 0.0, ctrl_period);

end