function [z,tau,flags]=wbr14_j2_projection(u,map,p,enabled)
% J2 离线候选。输入列 [TwL TwR TBL TBR FL FR]'，单位 N·m、N。
% map 按 LF LB RF RB 排列，每行 [F系数 Tp系数 补偿矩]，Tp=-TB。
% flags 第三项留作格式兼容，轴力不设固定上下界。
[z,tau,flags]=wbr14_j2_allocate(u,map,p,enabled);
if ~enabled || ~flags(1)
    return
end

% 强侧沿请求方向饱和。弱侧同向时最多按过载倍数放大，反向时等比缩小。
% 弱侧过零时保持零。强弱交换处两轮幅值相等，两分支在边界给出同一解。
W=p.wheelLimit;
[peak,strong]=max(abs(u(1:2)));
weak=3-strong;
r=peak/W;
z(strong)=sign(u(strong))*W;
if sign(u(weak))==sign(u(strong))
    z(weak)=sign(u(weak))*min(W,abs(u(weak))*r);
else
    z(weak)=sign(u(weak))*min(W,abs(u(weak))/r);
end
end
