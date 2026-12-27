function [F,U] = wbr14_loop(m,K,delay)
% 仅用于固定点小扰动检验，含 d0ce098 四路低通。无饱和、无状态切换。
% 状态顺序：14 态、4 路上拍滤波值、如有延迟则附加上一拍命令。
S = eye(14);
D = S([4 10 12 14],:);
A = diag([.6 .6 .01 .30]);
Z = [A*D eye(4)-A];
U = -K*([S zeros(14,4)]+D'*(Z-[D zeros(4)]));
F = [m.Ad zeros(14,4);Z];
if delay == 0
    F(1:14,:) = F(1:14,:)+m.Bd*U;
elseif delay == 1
    F = [F [m.Bd;zeros(4,6)];U zeros(6)];
    U = [U zeros(6)];
else
    error('Only zero and one tick are used for local tests');
end
end
