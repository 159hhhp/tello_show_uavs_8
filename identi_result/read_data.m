clear all; close all; clc;

load('E240328_115016.mat');

v     = [record_x.v];

angle   = [record_x.angle];
angle_v = [record_x.angle_v];
v_err_idx = find(abs(angle_v)>(pi/0.05/5));
angle_v(v_err_idx) = angle_v(v_err_idx-1);

yaw     = angle(3, :);


v_uav = v;
v_uav(1, :) = cos(yaw).*v(1,:) + sin(yaw).*v(2,:);
v_uav(2, :) = -sin(yaw).*v(1,:) + cos(yaw).*v(2,:);
v_uav(3, :) = v(3, :);
v_uav(4, :) = angle_v(3, :);

u_set = [[record_u.pitch_in]; [record_u.roll_in]; [record_u.throttle_in]; [record_u.yaw_in]];

figure(1); 
for i = 1:4
    subplot(4,1,i); hold on;
    plot(u_set(i, :)/100, 'k--');
    plot(v_uav(i, :), 'k');
end


x_i = u_set(1, :);
x_o = v_uav(1, :);

y_i = u_set(2, :);
y_o = v_uav(2, :);

z_i = u_set(3, :);
z_o = v_uav(3, :);

a_i = u_set(4, :);
a_o = v_uav(4, :);

return;
x_tf = tf(x);
y_tf = tf(y);
z_tf = tf(z);
a_tf = tf(a);

id_res.x_tf = tf(x);
id_res.y_tf = tf(y);
id_res.z_tf = tf(z);
id_res.a_tf = tf(a);
id_res.x_c  = x_c;
id_res.y_c  = y_c;
id_res.z_c  = z_c;
id_res.a_c  = a_c;

