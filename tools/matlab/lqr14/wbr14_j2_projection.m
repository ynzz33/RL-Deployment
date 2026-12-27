function [z,tau,flags]=wbr14_j2_projection(u,map,p,enabled)
% J2 离线候选。输入列 [TwL TwR TBL TBR FL FR]'，单位 N·m、N。
% map 按 LF LB RF RB 排列，每行 [F系数 Tp系数 补偿矩]，Tp=-TB。
% flags 依次表示轮矩越界、TB或髋冲突、触及轴力下界、执行髋投影。
if ~enabled
    [z,tau,flags]=wbr14_j2_allocate(u,map,p,false);
    return
end

% 单腿就地抬至原下界，避免另一腿被同步抬升。仍由原几何投影优先保轴力。
v=u;
v(5:6)=max(-10,u(5:6));
[z,tau,flags]=wbr14_j2_allocate(v,map,p,true);
flags(3)=any(u(5:6)<-10);
if ~flags(1)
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
