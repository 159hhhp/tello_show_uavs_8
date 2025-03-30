function tello = tello_init(ip)
% tello.command_port = command_port ;
% tello.state_port   = state_port   ;
tello.ip           = ip           ;        % Tello 1 的IP地址
% tello.udp_command  = udpport("LocalPort", tello.command_port);
% write(tello.udp_command, uint8('command'), tello.ip, tello.command_port);
end
