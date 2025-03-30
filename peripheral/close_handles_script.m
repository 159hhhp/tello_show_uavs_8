
% 
fprintf('清理程序使用的所有句柄\n');

fprintf('    1. 清理定时器. \n');
delete(timerfindall());

% ------------
fprintf('    2. 清理tello的udp句柄. \n');
try 
    fclose(tello.udp_command);
    fprintf('    2.1 关闭句柄tello1的udp句柄，成功. \n');
catch
    fprintf('    2.1 关闭句柄tello1的udp句柄，失败，此时应当无句柄. \n');
end


try 
    delete(tello.udp_command);
    fprintf('    2.2 删除句柄tello1的udp句柄，成功. \n');
catch
    fprintf('    2.2 删除句柄tello1的udp句柄，失败，此时应当无句柄. \n');
end


% ------------
fprintf('    3. 清理optitrack的句柄. \n');
try
    natnetclient.Uninitialize();
    fprintf('    3.2 反初始化句柄，成功. \n');
catch
    fprintf('    3.2 反初始化，失败，可能没有此句柄. \n');
end
