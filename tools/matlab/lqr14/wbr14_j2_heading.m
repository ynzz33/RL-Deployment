function [yawRef,rateRef,h] = wbr14_j2_heading(row,h,c)
% 原始 J2 输入，投入首拍 h=[]。返回连续航向 rad 和预算缩放前角速度 rad/s。
% 只用原驾驶指令检测松杆，避免驻车外环生成的速度被误当成重新给杆。
moving = row(16)~=0;
turning = row(18)~=0;
if isempty(h)
    h = struct('yaw',row(17),'yawCaptured',false,'turning',false,'moving',false);
end

% 转向时随车头，松转向首拍立即定向。直行停车也在双回中沿重新定向。
% 由停车再次直行时沿用本次捕获值，不能回退到日志中的旧航向。
if turning || h.turning || (h.moving && ~moving)
    delta = row(3)-h.yaw;
    h.yaw = h.yaw+atan2(sin(delta),cos(delta));
    h.yawCaptured = ~turning;
elseif ~h.yawCaptured
    h.yaw = row(17);
end
h.turning = turning;
h.moving = moving;

yawRef = h.yaw;
rateRef = row(18);
if h.yawCaptured
    err = row(3)-yawRef;
    rateRef = -c.yawGain*atan2(sin(err),cos(err))-c.yawRate*row(4);
end
end
