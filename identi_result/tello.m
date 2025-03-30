close all; clear all; clc;
% Tello的命令端口和状态端口
telloCommandPort = 8889;
telloStatePort = 8890;

telloIP = '192.168.50.204'; % Tello的默认IP地址

udpCommand = udpport("LocalPort", telloCommandPort);
write(udpCommand, uint8('command'), telloIP, telloCommandPort);


fig = figure('Name', 'Tello Control', 'KeyPressFcn', @(src, event)keyControl(src, event, udpCommand,telloIP,telloCommandPort));

waitfor(fig);

fclose(udpCommand);
delete(udpCommand);

disp('Exited and cleaned up.');


% 定义处理键盘按键的函数
function keyControl(src, event, udpCommand,telloIP,telloCommandPort)
v=100;
switch event.Key
    case 'escape'
        write(udpCommand, uint8('land'), telloIP, telloCommandPort); % 降落
        close(src);
    case 'uparrow'
        sendRCControl(udpCommand, telloIP, telloCommandPort,0,v,0,0)
    case 'downarrow'
        sendRCControl(udpCommand, telloIP, telloCommandPort,0,-v,0,0)
    case 'leftarrow'
        sendRCControl(udpCommand, telloIP, telloCommandPort,v,0,0,0)
    case 'rightarrow'
        sendRCControl(udpCommand, telloIP, telloCommandPort,-v,0,0,0)
    case '4'
        sendRCControl(udpCommand, telloIP, telloCommandPort,0,0,0, v);
    case '6'
        sendRCControl(udpCommand, telloIP, telloCommandPort, 0, 0, 0, -v);
    case '0'
        write(udpCommand, uint8('land'), telloIP, telloCommandPort); % 降落
    case '1'
        write(udpCommand, uint8('takeoff'), telloIP, telloCommandPort); % 起飞
    otherwise
        disp(['Pressed key: ', event.Key]);
end
end

function sendRCControl(udpObj, telloIP, telloCommandPort, leftRightVelocity, forwardBackwardVelocity, upDownVelocity, yawVelocity)
leftRightVelocity = clamp100(leftRightVelocity);
forwardBackwardVelocity = clamp100(forwardBackwardVelocity);
upDownVelocity = clamp100(upDownVelocity);
yawVelocity = clamp100(yawVelocity);

cmd = sprintf('rc %d %d %d %d', leftRightVelocity, forwardBackwardVelocity, upDownVelocity, yawVelocity);

write(udpObj, uint8(cmd), telloIP, telloCommandPort);
disp(['RC command sent: ', cmd]);
end

function value = clamp100(value)
value = max(-100, min(100, value));
end


