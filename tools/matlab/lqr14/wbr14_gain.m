function [K,rho] = wbr14_gain(m,p,split)
% 删除交叉项后再离散化，以同一个 7 自由度对象的两个对角块为消融组。
if split
    A = blkdiag(m.A(1:10,1:10),m.A(11:14,11:14));
    B = blkdiag(m.B(1:10,1:4),m.B(11:14,5:6));
    z = expm(p.dt*[A B;zeros(6,20)]);
    K = zeros(6,14);
    K(1:4,1:10) = dlqr(z(1:10,1:10),z(1:10,15:18),p.Q(1:10,1:10),p.R(1:4,1:4));
    K(5:6,11:14) = dlqr(z(11:14,11:14),z(11:14,19:20),p.Q(11:14,11:14),p.R(5:6,5:6));
else
    K = dlqr(m.Ad,m.Bd,p.Q,p.R);
end
if nargout>1
    rho = max(abs(eig(m.Ad-m.Bd*K)));
end
end
