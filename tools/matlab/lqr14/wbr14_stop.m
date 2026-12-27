function [e,s,diag] = wbr14_stop(e,K,y,height,s,c,dt,limit,odo)
% 仅 MATLAB 双支撑零速试验。正反同一条反馈律，不给反向行驶目标。
% s.x 默认从捕获点积算速度，轮角诊断用相对轮位移。不读仿真真位置。i 为有界位置积分。
v=y(2);
if isempty(s)
    s=struct('locked',false,'x',0,'i',0,'age',0,'zero',nan,'ready',0);
end
% 高度只用于停车位置先验，表端沿相邻斜率有限延伸，不裁剪物理高度或腿长。
a=(height-.19)/.05;
if c.extend
    a=min(2.2,max(-.4,a));     % 参考高度 0.170～0.300 m
else
    a=min(2,max(0,a));
end
j=1+min(1,max(0,floor(a)));
reference=c.heightRef(j)+(a-j+1)*(c.heightRef(j+1)-c.heightRef(j));
swing=max(abs(y([5 7])+c.look*y([6 8])));
pitch=abs(y(9)+c.look*y(10));
if ~s.locked
    if abs(v)<=c.capture && max(abs(y([5 7])))<=.15
        % 穿过低速区时先消除剩余速度，限时后也能捕获带偏差的低速状态。
        if abs(v)<=c.lockSpeed || s.ready>=c.lockWait
            s.locked=true;
            s.x=0;
            s.zero=odo;
        end
        s.ready=s.ready+dt;
    else
        s.ready=0;
    end
end
cap=0; progress=1;
if s.locked
    if c.parking
        if isfinite(s.zero), s.x=odo-s.zero; end
        e(1)=c.gain*s.x+s.i-reference;
        e(2)=c.holdVel*v;
        s.i=max(-c.correction,min(c.correction,s.i+dt*c.integral*s.x));
        if ~isfinite(s.zero), s.x=s.x+dt*v; end
    end
elseif c.braking
    e(1)=-reference;
    % 用短时外推的腿角、俯仰逐步收窄速度误差上限，再按两侧剩余轮矩取小。
    risk=max(swing/c.swing,pitch/c.pitch);
    s.age=s.age+dt;
    progress=1-c.blend*min(1,max(0,(risk-.90)/.10));
    cap=c.cap*progress*min(1,s.age/max(c.rise,dt));
    e(2)=min(cap,max(-cap,c.speedGain*v));
    if c.torque>0
        step=-K(1:2,2)*e(2);
        other=-K(1:2,:)*e-step;
        fraction=1;
        for side=1:2
            if abs(step(side))>1e-10
                f=(c.torque*limit-sign(step(side))*other(side))/abs(step(side));
                fraction=min(fraction,max(0,min(1,f)));
            end
        end
        e(2)=e(2)*fraction;
        progress=progress*fraction;
    end
end
% 锁点、相对位置、参考修正积分、位置误差、速度误差、制动上限、有效比例
diag=[double(s.locked);s.x;s.i;e(1);e(2);cap;progress];
end
