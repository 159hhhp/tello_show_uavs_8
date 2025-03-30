function cmd = gamepad2uavcmd(joy)
[axes, buttons, ~] = read(joy);
cmd.yaw      = axes(1);
cmd.throttle = -axes(2);
cmd.roll     = axes(4);
cmd.pitch    = -axes(5);
cmd.A        = buttons(1);
cmd.B        = buttons(2);
cmd.X        = buttons(3);
cmd.Y        = buttons(4);
cmd.LB       = buttons(5);
cmd.RB       = buttons(6);
cmd.back     = buttons(7);
cmd.start    = buttons(8);
end
