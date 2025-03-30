function [p, q, t] = getdata_from_optitrack(natnetclient)
%GETDATA_FROM_OPTITRACK_C 获取optitrack数据并初始化位姿矩阵

data = natnetclient.getFrame;
t = data.fTimestamp;

if(data.nRigidBodies < 1)
    warning('[OptiTrack] Cannot receive data.\n');
end

p = zeros(3, data.nRigidBodies);
q = zeros(4, data.nRigidBodies);

for i = 1:data.nRigidBodies
    p(:, i) = double([data.RigidBodies(i).x; data.RigidBodies(i).y; data.RigidBodies(i).z]);
    q(:, i) = double([data.RigidBodies(i).qw; data.RigidBodies(i).qx; data.RigidBodies(i).qy; data.RigidBodies(i).qz]);
    
    p(:, i) = [p(1, i); -p(3, i); p(2, i)];
    q_trans = [cos(pi/4), sin(pi/4)*[1,0,0]];
    q(:, i) = quatmultiply_c(q_trans, q(:, i)')'; % edit
    eul     = quat2eul(q(:, i)',"ZYX");
    q(:, i) = eul2quat([eul(1), eul(2), eul(3)-pi/2], "ZYX")';
end

end
