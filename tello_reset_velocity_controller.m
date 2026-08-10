function tello_s = tello_reset_velocity_controller(tello_s)
for i = 1:length(tello_s)
    tello_s(i).v_ctrl = velocity_controller_init();
end
end