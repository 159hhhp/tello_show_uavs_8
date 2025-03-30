function velocities = row_rotation1(current_positions)
% 功能：功能1排成排

% 延Y轴排成一排，中间飞机在原点
target_positions = [0,0,1.5; 0,1.5,1.5; 0,0.75,1.5; 0,-0.75,1.5; 0,-1.5,1.5];

% 定义控制器参数
Kp = 1.5;
  
% 计算误差
error = target_positions - current_positions; 

% 计算控制量       
velocities = Kp * error;  
end
