
while(true)
    [x1, x2, x3, x4, x5] = update_from_optitrack(natnetclient, t_now, ctrl_period, x1, x2, x3, x4, x5);
    [x1.p, x2.p, x3.p, x4.p, x5.p]
    
    pause(0.1);
end