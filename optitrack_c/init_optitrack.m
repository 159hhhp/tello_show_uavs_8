function natnetclient = init_optitrack(host_ip, client_ip)
% 创建natnet client
natnetclient = natnet;

fprintf( 'Connecting to the server\n' )
natnetclient.HostIP = host_ip;
natnetclient.ClientIP = client_ip;
natnetclient.ConnectionType = 'Multicast';
natnetclient.connect;
if ( natnetclient.IsConnected == 0 )
    fprintf( 'Client failed to connect\n' )
    fprintf( '\tMake sure the host is connected to the network\n' )
    fprintf( '\tand that the host and client IP addresses are correct\n\n' ) 
    error( '根本就没连上主机' );
end

% get the asset descriptions for the asset names
model = natnetclient.getModelDescription;
if ( model.RigidBodyCount < 1 )
    error( '没有读取到任何个体 :(');
end

end
