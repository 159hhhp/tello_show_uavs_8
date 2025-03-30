function [x1, x2, x3, x4, x5] = update_from_optitrack(natnetclient, t_now, ctrl_period, x1, x2, x3, x4, x5)
%UPDATE_FROM_OPTITRACK_C 更新位姿数据
%   它的定位貌似和函数'getdata_from_optitrack'重叠了。

data = natnetclient.getFrame;
fTimestamp = data.fTimestamp;   % 获取当前时间戳

% model = natnetclient.getModelDescription;
% if ( model.RigidBodyCount < 1 )
% 	warning('[OptiTrack] Cannot receive data.\n');
% end
if(data.nRigidBodies < 1)
    warning('[OptiTrack] Cannot receive data.\n');
end

% ???
p = [x1.p, x2.p, x3.p, x4.p, x5.p];
q = [x1.q, x2.q, x3.q, x4.q, x5.q];

for i = 1:data.nRigidBodies
    id = data.RigidBodies(i).ID;
    p = double([data.RigidBodies(i).x; data.RigidBodies(i).y; data.RigidBodies(i).z]);
    q = double([data.RigidBodies(i).qw; data.RigidBodies(i).qx; data.RigidBodies(i).qy; data.RigidBodies(i).qz]);

    p = [p(1); -p(3); p(2)];
    q_trans = [cos(pi/4), sin(pi/4)*[1,0,0]];
    q(:, 1) = quatmultiply(q_trans, q')';
    eul     = quat2eul(q(:, 1)',"ZYX");
    q(:, 1) = eul2quat([eul(1), eul(2), eul(3)-pi/2], "ZYX")';

    if(id == 1)
        x1 = plant_info(x1, p, q, fTimestamp, t_now, ctrl_period);
    elseif(id == 2)
        x2 = plant_info(x2, p, q, fTimestamp, t_now, ctrl_period);
    elseif(id == 3)
        x3 = plant_info(x3, p, q, fTimestamp, t_now, ctrl_period);
    elseif(id == 4)
        x4 = plant_info(x4, p, q, fTimestamp, t_now, ctrl_period);
    elseif(id == 5)
        x5 = plant_info(x5, p, q, fTimestamp, t_now, ctrl_period);
    end
end

end
