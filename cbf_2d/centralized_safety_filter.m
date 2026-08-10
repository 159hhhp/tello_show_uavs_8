
%{
                ********************************集中式CBF安全滤波器******************************
                依次传入以下数据：
                1、pos_all：所有智能体的位置--“2维列向量”构成的[2,N]矩阵[n号机的x，y：pos_all(1,n),pos_all(2,n)]'
                2、u_aim：  智能体的标称控制指令--“2维列向量”构成的2*N维列向量 
                3、safe_distance：安全裕度
                返回所有运动体速度:
                u_safe：“2维列向量”构成的2*N维列向量   
%}
function [u_safe] = centralized_safety_filter(pos_all, u_aim, safe_distance)
    opt           = optimset('Display','off');
    N = size(pos_all, 2) ;
%% 输入限幅

%% 参数设置
    radius_agent  = 0.15;               %运动体半径（假设所有运动体膨胀圆半径一致）
    Len_site = 3.0+safe_distance;       %场地大小设置。Len对应x轴，Wid对应y轴
    Wid_site = 3.0+safe_distance;
    u_weight = ones(1, N);              %智能体优先级系数（对应QP中权重矩阵）默认全为1
%% 边界的4*N个安全约束：A_boundary*X<h_boundary(未扣除radius_agent)
%A_boundary为[4*N,2*N]矩阵,对应约束[px+;px-;py+;py-]*[vx,vy]'
A_init = eye(2*N);
A_boundary = zeros(4*N, 2*N);
A_boundary(1:2:end, :) = A_init;
A_boundary(2:2:end, :) = -A_init;     % 行向量，边界约束矩阵A
%h_boundary为4*N维列向量[bx+;bx-;by+;by-]
h_boundary = zeros(4*N, 1);
bondary_temp = reshape(pos_all, [], 1);
h_boundary(1:2:end) = -bondary_temp;
h_boundary(2:2:end) = +bondary_temp;
bondary_temp2 = reshape(repmat([Len_site,Wid_site], 2, N), [], 1);
h_boundary = h_boundary + bondary_temp2;
%% 运动体之间的安全约束：A*X<h
A = zeros(N*(N-1)/2,N*2);
for i = 1 : N-1
%单智能体约束处理
    position_copy                = pos_all;   
    position_copy(:,i) = [];                                
    pos_obstacles                = position_copy;           
    A_s = (pos_obstacles - pos_all(:,i))';                  % 行向量(障碍物方向)构成的矩阵[A的分子部分(o-p）]
    h_s = vecnorm(A_s')';                                   % 把行向量（方向）转换成列方向，vecnorm求矩阵的每一列求范数，返回h_s为一个列向量
    A_s = A_s./h_s;                                         %矩阵./列向量；A_s为单位向量（方向），行向量构成的矩阵[A_s=(o-p)/||o-p||_2]
    h_s = h_s - radius_agent * 2;
%合成集中式CBF约束矩阵
    for j = 1 : N-i
       past_line = N*i - N + (-i*i+i)/2;
       line_now = past_line + j;
       A(line_now,(2*i-1):2*i) = A_s(j+i-1,:);
       A(line_now,(2*(j+i)-1):2*(j+i)) = -A_s(j+i-1,:);
       h(line_now) = h_s(j+i-1); 
    end
end
%% 合成集中CBF
    A_final = [A ; A_boundary];
    h_final = [h'; h_boundary];
%衰减率与安全裕度设置
for i = 1:length(h_final)
    if(h_final(i)-safe_distance > 0)
        alpha = 2.0;                                  % alpha取值需要 ≤ 1/T    T为主函数循环的周期
        b(i,1) = alpha*(h_final(i)-safe_distance);    % h(x) = h-D
    else
        alpha = 0.5;
        b(i,1) = alpha*(h_final(i)-safe_distance);    % h(x) = h-D
%         fprintf('%d is_crashed\n',i);
    end
end
% 集中式QP权重矩阵                             
u_weight = reshape(repmat(u_weight, 2, 1), 1, []);
E_2N = eye(2*N);
for i = 1:(2*N)
    E_2N(i, i) = E_2N(i, i) * u_weight(i);
    u_aim(i) =    u_aim(i) * u_weight(i);
end

%集中QP求解
lb = -0.7 * ones(2*N, 1);
ub =  0.7 *ones(2*N, 1);
[u_safe, fval, exitflag, output, lambda] =  quadprog(E_2N, -u_aim, A_final, b, [],[],lb,ub,[],opt);   %使用格式min 1/2*(E_2N-2)*u^2+(-u_aim)u       (A)u<(b)

%无解告警
if(exitflag == -2)
    fprintf('QP is infeasible.\n');
    u_safe = zeros(2*N,1);
end

end


