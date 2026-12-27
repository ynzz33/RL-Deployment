function [x,u] = wbr14_point(L,theta,p)
% 双轮同一地平面的相容展开点。不等角时分别保留左右腿的投影。
proj = L.*cos(theta);
phi = atan((proj(1)-proj(2))/(2*p.b));
[x,u] = wbr14_trim(mean(proj)*cos(phi),p);
x([5 7]) = theta;
x(11) = phi;
% 等分竖向载荷，只是输入展开值，不强制非零倾角静止。
u(5:6) = u(5:6).*cos(theta)*cos(phi);
end
