function natnetclient = init_optitrack(host_ip, client_ip)
disp('[OptiTrack] Creating Client.')
assemblyInfo = NET.addAssembly(fullfile(pwd,'\optitrack\NatNetML.dll'));

% Create an instance of a NatNet client
natnetclient = NatNetML.NatNetClientML(0); % Input = iConnectionType: 0 = Multicast, 1 = Unicast
version = natnetclient.NatNetVersion();
fprintf( '[OptiTrack] NatNet Client Version : %d.%d.%d.%d\n', version(1), version(2), version(3), version(4) );

% Connect to an OptiTrack server (e.g. Motive)
fprintf('[OptiTrack] Connecting to OptiTrack Server.\n');

% Connect to another computer's stream.
LocalIP = char(client_ip); % Enter your local IP address
ServerIP = char(host_ip); % Enter the server's IP address
flg = natnetclient.Initialize(LocalIP, ServerIP); % Flg = returnCode: 0 = Success


if (flg == 0)
    fprintf('[OptiTrack] Initialization Succeeded\n');
else
    error('[OptiTrack] Initialization Failed\n');
end


dataDescriptions = natnetclient.GetDataDescriptions();
if(dataDescriptions.Count < 1 || dataDescriptions.Item(0).type ~= 1)
    % 0 markerset, 1 rigid body, 2 skeleton, 3 unknown
    dataDescriptions
    error('[OptiTrack] This experiment needs ONE rigid body\n');
elseif(dataDescriptions.Item(0).type == 1)
    fprintf('\n\tRigid Body : %s\t\t(ID=%d, ParentID=%d)\n', char(dataDescriptions.Item(0).Name),dataDescriptions.Item(0).ID,dataDescriptions.Item(0).parentID);
end


% [p, q] = getdata_from_optitrack(natnetclient);

end