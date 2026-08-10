function tello_s = update_from_optitrack(natnetclient, t_now, ctrl_period, tello_s)
%UPDATE_FROM_OPTITRACK_C 更新位姿数据
%   功能貌似和函数'getdata_from_optitrack'重叠了。

data = natnetclient.getFrame;
fTimestamp = data.fTimestamp;   % 获取当前时间戳

if(data.nRigidBodies < 1)
    warning('[OptiTrack] Cannot receive data.\n');
end

% p = [x1.p, x2.p, x3.p, x4.p, x5.p, x6.p, x7.p, x8.p];
% q = [x1.q, x2.q, x3.q, x4.q, x5.q, x6.q, x7.q, x8.q];

for i = 1:data.nRigidBodies
    id = data.RigidBodies(i).ID;
    p = double([data.RigidBodies(i).x; data.RigidBodies(i).y; data.RigidBodies(i).z]);
    q = double([data.RigidBodies(i).qw; data.RigidBodies(i).qx; data.RigidBodies(i).qy; data.RigidBodies(i).qz]);

    p = [p(1); -p(3); p(2)];
    q_trans = [cos(pi/4), sin(pi/4)*[1,0,0]];
    q(:, 1) = quatmultiply(q_trans, q')';
    eul     = quat2eul(q(:, 1)',"ZYX");
    q(:, 1) = eul2quat([eul(1), eul(2), eul(3)-pi/2], "ZYX")';

    tello_s(id).info = plant_info(tello_s(id).info, p, q, fTimestamp, t_now, ctrl_period);
end

end
