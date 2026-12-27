function m = wbr14_linear(x,u,p)
% 对非线性加速度整体线性化。展开点与平衡点不同，保留仿射项和残差。
[f,g] = wbr14_plant(x,u,p);
A = zeros(14); B = zeros(14,6);
A(1:2:end,2:2:end) = eye(7);
B(2:2:end,:) = g.M\g.G;
for j=5:14
    e = zeros(14,1); e(j)=1e-6;
    A(:,j) = (wbr14_plant(x+e,u,p)-wbr14_plant(x-e,u,p))/(2*e(j));
end
c = f-A*x-B*u;
Z = expm(p.dt*[A B c;zeros(7,21)]);
m = struct('A',A,'B',B,'c',c,'Ad',Z(1:14,1:14),'Bd',Z(1:14,15:20), ...
    'fd',Z(1:14,21),'x',x,'u',u,'residual',f,'M',g.M,'G',g.G);
end
