function [pos,s] = wbr14_stop_encoder(s,x,y,L,p,t,k)
% 离线轮角通道。仅传感器生成侧可见仿真速度真值；不读 x(1) 或世界位置。
% 假定展开连续、安装符号已与 motor_feedback.cpp 对齐。支持量化、间歇采样和轮地滑差。
r=p.r; dt=p.dt; scale=2*pi/(8192*15.3333333);
slip=0; period=1;
if isfield(t,'wheelSlip'), slip=t.wheelSlip(k); end
if isfield(t,'encoderPeriod'), period=t.encoderPeriod; end
% 模拟源：vW = v ± b*yawRate + d(L sin theta)/dt。
% 按原 LQR 轮速补偿的逆关系生成转角观测，测试中允许轮地相对滑动。
speed=x(2)+[-p.b;p.b]*x(4)+slip;
truth=L.*sin(x([5 7]))+r*(x([5 7])+2*x(9));
if isempty(s)
    s=struct('distance',zeros(2,1),'prior',speed,'offset',truth,'position',0,'start',k);
else
    s.distance=s.distance+dt*.5*(s.prior+speed);
end
s.prior=speed;
if mod(k-s.start,period)==0
    angles=round((s.distance+truth-s.offset)/(r*scale))*scale;
    % 使用传感器观测值做逆补偿，不能用真实速度差修正锁点。
    corr=L.*sin(y([5 7]))+r*(y([5 7])+2*y(9));
    s.position=mean(r*angles-corr);
end
pos=s.position;
end
