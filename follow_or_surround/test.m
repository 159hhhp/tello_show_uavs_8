close all; clear; clc;

% The step of the simulation.
dt = 50e-3;
% The running times
N = 20*round(1/dt);

p_ctrl_1 = position_controller_init();
p_ctrl_2 = position_controller_init();

distance = 1;
p_uav1 =   [ 2;-1;-1];
p_uav2 =   [-1; 2;-1];
p_target = [ 0; 0; 0];
v_target = [0.7;0.7; 0.0];

figure;
axis([-1,15,-1,15,-1,1]);
hold on;
grid on;
set(gcf, 'position', [50, 50, 600, 450]);
for k = 1:N
    x_target = p_target(1);
    y_target = p_target(2);
    z_target = p_target(3);
    x_uav1   = p_uav1(1);
    y_uav1   = p_uav1(2);
    z_uav1   = p_uav1(3);
    x_uav2   = p_uav2(1);
    y_uav2   = p_uav2(2);
    z_uav2   = p_uav2(3); 
    v_theta  = atan2(v_target(2), v_target(1));

    plot3(x_target,y_target,z_target,'r--o');
    plot3(x_uav1,y_uav1,z_uav1,'c--o');
    plot3(x_uav2,y_uav2,z_uav2,'b--o');
    drawnow;
    pause(0.005);
    if k < N
        clf;
    end
    axis([-1,15,-1,15,-1,1]);
    hold on;
    grid on;
    set(gcf, 'position', [50, 50, 600, 450]);

    [v_uav1, v_uav2, ~, ~] = surround(p_ctrl_1, p_ctrl_2, dt, x_target, y_target, z_target, v_theta, ...
        x_uav1, y_uav1, z_uav1, x_uav2, y_uav2, z_uav2, distance);
    p_uav1   = uav(p_uav1, v_uav1);
    p_uav2   = uav(p_uav2, v_uav2);
%     [vx_uav1, vy_uav1, vz_uav1] = follow(p_ctrl_1, dt, x_target, y_target, z_target, v_theta, ...
%         x_uav1, y_uav1, z_uav1,distance);
%     p_uav1   = uav(p_uav1, [vx_uav1;vy_uav1;vz_uav1]);
%     p_uav2   = uav(p_uav2, [p_ctrl_2.vx;p_ctrl_2.vy;p_ctrl_2.vz]);
    p_target = uav(p_target,v_target);
end

% uav model
function p = uav(p_current, u)
dt = evalin('base', 'dt'); 
p = p_current + u*dt;
end