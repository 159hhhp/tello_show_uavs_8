
%{
                ********************************分布式CBF安全滤波器******************************
                依次传入以下数据：
                1、pos_all：所有智能体的位置--“2维列向量”构成的[2,N]矩阵[n号机的x，y：pos_all(1,n),pos_all(2,n)]'
                2、u_aim：  智能体的标称控制指令--“2维列向量”构成的2*N维列向量 
                3、safe_distance：安全裕度
                4、wifi_distance:通讯、避障距离（仿真中不存在时钟同步，此变量仅表示安全约束的邻域半径）
                返回:
                u_safe：计算10次的结果
                u_safe_100： 计算NUM_iter次的结果
                min_dis：  由pose_all生成的，一个控制周期内的任意辆车之间距离的最小值              
%}
function [u_safe_30,min_dis] = distributed_safety_filter(pos_all, u_aim, safe_distance, wifi_distance)
    N = size(pos_all, 2) ;
    N_Ds = zeros(1, N);
    min_dis = 10;
    u_aim    = reshape(u_aim, [], 1);
%% 参数设置
    radius_agent  = 0.15;               %运动体半径（假设所有运动体膨胀圆半径一致）
    NUM_iter      = 50;
%% 运动体之间的安全约束：A*X<h
Fst = zeros(N,N);
Sec = zeros(N,N);
for i = 1 : N
%单智能体约束处理
    position_copy                = pos_all;   
%     position_copy(:,i) = [];
    pos_obstacles                = position_copy;           
    A_s = (pos_obstacles - pos_all(:,i))';                  % 行向量(障碍物方向)构成的矩阵[A的分子部分(o-p）]
    h_s = vecnorm(A_s')';                                   % 把行向量（方向）转换成列方向，vecnorm求矩阵的每一列求范数，返回h_s为一个列向量
    h_s(i) = 10;                                            % A_ii为0向量，h_ii也为0
    for w = 1 : N
        if(h_s(w)<(safe_distance + 2*radius_agent + wifi_distance))                                     
            N_Ds(i) = N_Ds(i)+1;
        end
    end
    A_s = A_s./h_s;                                         % 矩阵./列向量；A_s为行单位向量（方向），行向量构成的矩阵[A_s=(o-p)/||o-p||_2]
    h_s = h_s - radius_agent * 2;
    min_dis = min(min_dis,min(h_s));
    h_s = h_s - safe_distance;
    for w = 1 : N
        if(h_s(w)<0)                                      
            h_s(w) = 0.5*h_s(w);
        else
            h_s(w) = 2.0*h_s(w);
        end
    end
    Fst(:,i) = A_s(:,1);                                    
    Sec(:,i) = A_s(:,2);
    B(:,i) = h_s;
end
%A_s为：2维行向量A_ij(A_11到A_1N)堆叠成的约束矩阵。最终希望使用A(i,j)保存A_ij，由于matlab中矩阵的元素不能是向量，故将A_s拆为两个矩阵，
%即A_ij=[FST(i,j),Sec(i,j)]。此处A_ij表示的其实是理论推导中的A_ji,该bug已在2024930更正，但DCBF中lamda_ij仍有问题（牵扯过多最终使用bug+bug解决）
%% 衰减率与安全裕度设置
Fst = Fst';
Sec = Sec';
x = zeros(2*N,1);
lamda = 1.0*ones(N,N);                %初始化lambda
for iter = 1:NUM_iter
    %Mr.Hong：智能体上迭代v和lamda
%         [x,lamda] = DCBF(x,u_aim,lamda,Fst,Sec,B,N);
    %在“约束”上迭代lamda，x(M)=F(lamda(M))
    [x,lamda] = DG_lamda(u_aim,lamda,Fst',Sec',B,N, N_Ds, wifi_distance);
%     if iter==10
%         u_safe = x;
%     end
end
u_safe_30 = x;
end







