function [K,rho] = wbr14_gain(m,p)
% 联合求解本工作点的全部 14 个状态、6 个输入。
K = dlqr(m.Ad,m.Bd,p.Q,p.R);
if nargout>1
    rho = max(abs(eig(m.Ad-m.Bd*K)));
end
end
