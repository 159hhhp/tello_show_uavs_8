function [p, q, t] = getdata_from_optitrack(natnetclient)
data = natnetclient.GetLastFrameOfData();
t = data.fTimestamp;

if(data.nRigidBodies < 1)
    warning('[OptiTrack] Cannot receive data.\n');
end

p = zeros(3, data.nRigidBodies);
q = zeros(4, data.nRigidBodies);
for i = 1:data.nRigidBodies
    p(:, i) = double([data.RigidBodies(i).x; data.RigidBodies(i).y; data.RigidBodies(i).z]);
    q(:, i) = double([data.RigidBodies(i).qw; data.RigidBodies(i).qx; data.RigidBodies(i).qy; data.RigidBodies(i).qz]);

    % p and q are the position data and attitude data from the workspace, 
    % and they need to be taken as a coordinate transformation into a 
    % user-defined coordinate.
    p(:, i) = [p(1, i); -p(3, i); p(2, i)];
    q_trans = [cos(pi/4), sin(pi/4)*[1,0,0]];
    q(:, i) = quatmultiply(q_trans, q(:, i)')';
    eul     = quat2eul(q(:, i)',"ZYX");
    q(:, i) = eul2quat([eul(1), eul(2), eul(3)-pi/2], "ZYX")';
end
end