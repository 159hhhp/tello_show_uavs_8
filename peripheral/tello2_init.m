
function tello2 = tello2_init(command_port, state_port, ip)
tello2.command_port = command_port ;
tello2.state_port   = state_port   ;
tello2.ip           = ip           ;        % Tello 2 的IP地址
tello2.udp_command  = udpport("LocalPort", tello2.command_port);
write(tello2.udp_command, uint8('command'), tello2.ip, tello2.command_port);
end