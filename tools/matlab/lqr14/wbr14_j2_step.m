function [raw,z,hip,s,d]=wbr14_j2_step(row,K,c,s,p)
% row 1..14 状态，15..28 目标，29..30 实测腿长，31..32 原支撑前馈，
% 33 偏航预算，34 轮角补偿里程，35 双轮平均切向速度，36..47 为 VMC 与补偿。
% 只在独立实验中使用，不改变 J1 控制路由。历史在每段真实投入开始时清空。
if isempty(s)
    s=struct('travelled',false,'turning',false,'yawCaptured',false,'yaw',0,'quiet',0,...
        'locked',false,'origin',0,'travelState',[],'headingState',[]);
end
x=row(1:14);goal=row(15:28);
% J1 只按历史日志原值复算。J2 任何状态都不允许从原目标继承位移偏置。
if ~c.historical,goal(1)=0;end
moving=goal(2)~=0;turn=goal(4)~=0;
idle=~moving && ~turn;
if moving || turn
    s.travelled=true;
    s.locked=false;
    if c.holdReleaseYaw,s.yawCaptured=false;end
end
% 未收到行驶/转向指令前，不启动驻车附加修正。
apply=s.travelled && idle;
if c.longitudinal
    [x(1),goal(2),s.travelState]=wbr14_j2_longitudinal(row,s.travelState,c);
    s.locked=s.travelState.locked;
    s.origin=s.travelState.origin;
elseif c.position && s.travelled
    % 转向过程中不追之前的纵向位置。双回中后，以当前本地里程为原点。
    % 捕获仍使用原车的低速、腿姿态范围，未捕获时不追人为设定的远点。
    if apply && ~s.locked && abs(x(2))<.15 && max(abs(x([5 7])))<=.15
        s.locked=true;s.origin=row(34);
    end
    x(1)=0;goal(1)=0;
    if s.locked,x(1)=row(34)-s.origin;end
    if apply
        goal(2)=-c.positionRate*x(1)-c.speedLead*c.speedScale*tanh(x(2)/c.speedScale);
    end
end
% 分离模式松转向后先消去角速度，再锁实际航向。仅参考状态有变化，不作用于使能。
if c.heading
    [goal(3),goal(4),s.headingState]=wbr14_j2_heading(row,s.headingState,c);
    s.yawCaptured=s.headingState.yawCaptured;
elseif c.holdReleaseYaw && apply
    if ~s.yawCaptured,s.yaw=x(3);s.yawCaptured=true;end
    goal(3)=s.yaw;
elseif turn
    s.turning=true;s.yawCaptured=false;s.quiet=0;
elseif c.yawLock && s.turning
    if abs(x(4))<=.10,s.quiet=s.quiet+1;else,s.quiet=0;end
    goal(3)=x(3);
    if s.quiet>=30
        s.yaw=x(3);s.yawCaptured=true;s.turning=false;
    end
elseif c.yawLock && s.yawCaptured
    goal(3)=s.yaw;
end
e=x-goal;
angle=atan2(sin(e(3)),cos(e(3)));
if apply && ~c.heading
    goal(4)=-c.yawGain*angle-c.yawRate*x(4);
end
ratio=(K(1,3)-K(2,3))/(K(1,4)-K(2,4));
scale=min(1,row(33)/max(eps,abs(goal(4)-ratio*angle)));
e(3)=scale*angle;e(4)=x(4)-scale*goal(4);
raw=-K*e;
raw(5:6)=raw(5:6)+row(31:32);
delta=0;
if apply && c.relativeDamping~=0 && s.locked
    % 低腿相对运动阻尼仅用于消融。按原轮矩余量取共同增量，不更改左右力差。
    share=min(1,max(0,(.20-mean(row(29:30)))/.06));
    freeLo=-p.wheelLimit-min(raw(1:2));freeHi=p.wheelLimit-max(raw(1:2));
    if freeLo<=0 && freeHi>=0
        delta=min(freeHi,max(freeLo,-share*c.relativeDamping*(row(35)-x(2))));
        raw(1:2)=raw(1:2)+delta;
    end
end
map=reshape(row(36:47),4,3);
if c.projection
    % 轮矩候选只对比共/差模分配。保留本车原轴力下界共模规则和姿态力差。
    base=raw;rise=max(0,-10-min(raw(5:6)));base(5:6)=base(5:6)+rise;
    [z,hip,flags]=wbr14_j2_projection(base,map,p,true);
    flags(3)=rise>0;
else
    [z,hip,flags]=wbr14_j2_allocate(raw,map,p,c.allocate);
end
d=[double(s.locked);double(s.yawCaptured);e(1);e(2);e(3);e(4);delta;flags];
end
