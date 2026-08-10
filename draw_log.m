clear all; clc; close all;

load('E250506_234159.mat');

p_ref_1 = [tello_s_buffer(1, :).p_ref];
p_ref_7 = [tello_s_buffer(7, :).p_ref];

info_1 = [tello_s_buffer(1, :).info];
p_1    = [info_1.p];
v_1    = [info_1.v];
t_now_1 = [info_1.t_now];
v_ctrl_1   = [tello_s_buffer(1, :).v_ctrl];
roll_in_1  =  [v_ctrl_1.roll_in];
pitch_in_1 =  [v_ctrl_1.pitch_in];

info_7 = [tello_s_buffer(7, :).info];
p_7    = [info_7.p];


figure(1); hold on; axis equal;
plot3(p_ref_1(1, :), p_ref_1(2, :), p_ref_1(3, :), 'r--', 'DisplayName', 'pref 1');
plot3(p_ref_7(1, :), p_ref_7(2, :), p_ref_7(3, :), 'b--', 'DisplayName', 'pref 7');

plot3(p_1(1, :), p_1(2, :), p_1(3, :), 'r-', 'DisplayName', 'p 1');
plot3(p_7(1, :), p_7(2, :), p_7(3, :), 'b-', 'DisplayName', 'p 7');

view(3)
legend;
grid minor;


figure(2); 
subplot(2,1,1); hold on; 
plot(t_now_1, v_1(1, :), 'r-')
plot(t_now_1, pitch_in_1/100, 'r--')
xlabel('vx, pitch');
subplot(2,1,2); hold on; 
plot(t_now_1, v_1(2, :), 'b-')
plot(t_now_1, -roll_in_1/100, 'b--')
xlabel('vy, roll');

in  = pitch_in_1'/100;
out = v_1(1, :)';





