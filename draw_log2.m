clear all; clc; close all;

load('E250507_164355.mat');

for i = 1:size(tello_s_buffer, 1)
    p_ref{i}  = [tello_s_buffer(i, :).p_ref];
    info_temp = [tello_s_buffer(i, :).info];
    p{i}      = [info_temp.p];
end

figure(1);
clr = 'rbmkrbmk';
for i = 1:size(tello_s_buffer, 1)

    subplot(2,4,i); hold on; axis equal;
    plot3(p_ref{i}(1, :), p_ref{i}(2, :), p_ref{i}(3, :), [clr(i), '--'], 'displayname', ['p ref', num2str(i)]);
    plot3(p{i}(1, :), p{i}(2, :), p{i}(3, :), [clr(i), '-'], 'displayname', ['p', num2str(i)]);
%     view(3)
    legend;
    grid minor;
end





