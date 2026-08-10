function puanduanIP(specificDevices)
    % 主程序循环显示特定设备是否在线，直到全部在线则跳出循环
    
    fprintf('开始监控特定设备在线状态...\n');
    
    while true
        % 扫描特定设备
        aliveIPs = scanSpecificDevices(specificDevices);
        
        % 检查是否所有设备都在线
        if isequal(sort(aliveIPs), sort(specificDevices))
            fprintf('\n所有设备均在线，监控结束。\n');
            break;
        else
            % 找出离线设备
            offlineDevices = setdiff(specificDevices, aliveIPs);
            fprintf('\n当前有设备离线：\n');
            disp(offlineDevices);
            fprintf('3 秒后重新扫描...\n');
            pause(3); % 暂停 3 秒后重新扫描
        end
    end
end

function aliveIPs = scanSpecificDevices(specificDevices)
% scanSpecificDevices 检查特定设备是否在线
%   aliveIPs = scanSpecificDevices()
%   返回一个 cell 数组，包含所有在线的特定设备的 IP 地址。

    % 导入 Java 网络接口类
    import java.net.NetworkInterface
    import java.net.Inet4Address

    localIP = '';
    prefixLen = [];

    % 获取本机 IPv4 地址和子网掩码长度
    nets = NetworkInterface.getNetworkInterfaces();
    while nets.hasMoreElements()
        nif = nets.nextElement();
        if nif.isUp() && ~nif.isLoopback() && ~nif.isVirtual()
            ifaces = nif.getInterfaceAddresses();
            for k = 0:ifaces.size()-1
                ia = ifaces.get(k);
                addr = ia.getAddress();
                if isa(addr, 'java.net.Inet4Address')
                    localIP = char(addr.getHostAddress());
                    prefixLen = ia.getNetworkPrefixLength();
                    break;
                end
            end
        end
        if ~isempty(localIP)
            break;
        end
    end

    if isempty(localIP)
        error('未能获取本机 IPv4 地址，请检查网络连接。');
    end

    % 设置 ping 命令（平台兼容）
    if ispc
        pingCmd = 'ping -n 1 -w 200 ';
    else
        pingCmd = 'ping -c 1 -W 1 ';
    end

    % 检查特定设备是否在线
    aliveIPs = {};
    fprintf('检查特定设备是否在线...\n');
    for i = 1:length(specificDevices)
        targetIP = specificDevices{i};
        [status, ~] = system([pingCmd, targetIP]);
        if status == 0
            aliveIPs{end+1} = targetIP; %#ok<AGROW>
            fprintf('  在线: %s\n', targetIP);
        else
            fprintf('  离线: %s\n', targetIP);
        end
    end

    fprintf('\n检查完成，共发现 %d 台在线设备：\n', numel(aliveIPs));
    disp(aliveIPs);
end

