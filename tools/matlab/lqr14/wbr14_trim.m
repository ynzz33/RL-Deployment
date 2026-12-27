function [x,u] = wbr14_trim(H,p)
% 直腿、平地静止。重力项已包括腿重及升降质量变化，两个轴力共同配平。
x = zeros(14,1); x(13) = H;
u = zeros(6,1);
[~,g] = wbr14_plant(x,u,p);
u(5:6) = g.gravity(7)/2;
assert(norm(g.G*u-g.gravity,inf)<1e-9,'trim is not stationary');
end
