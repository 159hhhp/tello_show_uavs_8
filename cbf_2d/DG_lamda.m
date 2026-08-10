


%{
    一次分布式求解过程u_aimi不变,A_s&h_s不变;
                ROScore需要维护以下数据：
                1、N*N维矩阵aij：    表示存在安全约束的图，aij=1存在安全约束，aij=0 无安全约束
                2、N*N维矩阵lamda：  保存迭代过程的拉格朗日乘子lamdaij_k 
                3、N*m维数组x：      保存迭代过程的全部优化变量x_k
                调用该求解器需要传入的参数：
                1.扩维矩阵A，大小为（N，2*N）
  
%}
%[x1,x2,lamda12,lamda21](x1,x2,u_aim,lamda12,lamda21,A_12,A_21,h_12)
function [x,lamda] = DG_lamda(u_aim,lamda,Fst,Sec,B,N, N_Ds, Ds)
% 初始化参数
% tau_x = 0.25; % x的+迭代步长
% tau_lamda = 0.2; % lamda的迭代步长
x_new = zeros(2*N,1);
lamda_new = ones(N,N);
% 在local更新一步x_new：使用local：xi, lamdaij     u_aimi[private]
for i = 1 : N
    [x_new(2*i-1:2*i)] = onestep_x(u_aim((2*i-1):(2*i)), lamda(:,i), [Fst(:,i), Sec(:,i)]',N);
end
% 更新ROScore上x[i]    publish:xi_new;
    x = x_new;
% 更新local副本：在本地以数组/矩阵形式保存x_new[]/lamda[][]；subscribe:xj_new,lamdaji;

%在local更新一步lamdaij（j属于N_i）：梯度下降法求解；
for i = 1 : N
    for j = 1 : N
        if(j==i)
            lamda_new(i,j) = 0;
        elseif(B(i,j)>=0.5*Ds)
            lamda_new(i,j) = 0;  
        else
            lamda_new(i,j) = onestep_lamda(x(2*i-1:2*i),x(2*j-1:2*j),[Fst(i,j), Sec(i,j)],B(i,j),lamda(i,j),N_Ds(i), N_Ds(j));
        end
    end
end
%更新ROScore上lamdaij
    lamda = lamda_new;
end


function [xi_new] = onestep_x(u_aimi,lamda,A_i,N)
       %% 计算梯度gradL：设置标称值▽f&▽g
       xi = u_aimi;
       for j =1:N
            xi = xi - 0.5*lamda(j) * A_i(:,j);    %二维列向量     %该程序依赖此处的bug运行，推测是矩阵索引ij保存的数据是ij导致
       end
       xi = limit_velocity(xi);
        % 更新 x
       xi_new = xi;
        
end
function [lamdaij_new] = onestep_lamda(xi, xj, A_s, h_s, lamdaij,Ni, Nj)
        %% 设置约束g（x_k）
        g = -A_s*(xi-xj) - h_s;
        % 更新 lamda
        lamdaij_new = max(0,(lamdaij + 0.5*g));  %将max(0, c)改为c则变成等式约束
        if((Ni+Nj)==0)
            error('存在Ni+Nj=0');
        end
end

function limited_velocity = limit_velocity(velocity)
    speed = norm(velocity);    
    v_max = 1.0;
    if speed <= v_max
        limited_velocity = velocity;
    else
        limited_velocity = v_max*velocity/speed;
    end
end
