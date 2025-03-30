% Initialize or update the plant struct
function x1 = plant_info(x1, p, q, fTimestamp, t_now, ctrl_period)
if(isempty(x1))
    % initialize the plant struct
    x1.t_now  = t_now - ctrl_period;           % init the time
    x1.t_last = t_now - 2*ctrl_period;
    x1.fTimestamp_last = fTimestamp - ctrl_period;
    
    % position 
    x1.p      = zeros(3, 1);        % position, m
    x1.v      = zeros(3, 1);        % velocity, m/s
    x1.a      = zeros(3, 1);        % acceleration, m/s^2
    
    % attitude
    x1.q     = zeros(4, 1);  % quaternion, [cos(theta/2), sin(theta/2)*[v1,v2,v3]]
                            %             |[v1,v2,v3]| = 1
    x1.angle        = zeros(3, 1);
    x1.angle_v      = zeros(3, 1);
    x1.angle_a      = zeros(3, 1);

    x1.p_last = zeros(3, 1);
    x1.v_last = zeros(3, 1);
    x1.q_last = zeros(4, 1);
    x1.angle_last   = zeros(3, 1);
    x1.angle_v_last = zeros(3, 1);
end

% update the plant struct
x1.t_last = x1.t_now;         % update the time
x1.t_now  = t_now;
x1.feedback_period = fTimestamp - x1.fTimestamp_last;
x1.fTimestamp_last = fTimestamp;

% record last state
x1.p_last = x1.p;
x1.v_last = x1.v;
x1.q_last = x1.q;
x1.angle_last   = x1.angle;
x1.angle_v_last = x1.angle_v;

% positions
x1.p = p;
x1.v = (x1.p - x1.p_last) / x1.feedback_period;   % velocity, m/s
x1.a = (x1.v - x1.v_last) / x1.feedback_period;   % acceleration, m/s^2
% x1.v = x1.v*0.5 + x1.v_last*0.5;

% attitude
x1.q      = q;
[x1.angle(3), x1.angle(2), x1.angle(1)] = quat2angle(q', 'ZYX');
x1.angle_v = atan2(sin(x1.angle-x1.angle_last), cos(x1.angle-x1.angle_last)) / x1.feedback_period; % angular velocity, rad/s 
x1.angle_a = (x1.angle_v - x1.angle_v_last) / x1.feedback_period; % angular acceleration, rad/s^2
end