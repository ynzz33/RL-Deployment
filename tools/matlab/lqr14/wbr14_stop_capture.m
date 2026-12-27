function [winner,screen,ranked]=wbr14_stop_capture(p,b,base,w)
% 低速松杆时，立刻锁定可能先前移再拉回。比较有限等待能否减小总路程和回摆。
% 保留宽捕获区，冷启动零速仍立即锁住；不依据仿真世界位置决定切换。
settings=[.10 0 w.stop.holdVel; .10 0 1.8; .05 .14 1.5; .03 .10 1.5; ...
    .03 .18 1.5; .02 .26 1.5; .03 .18 1.75; .02 .22 1.9; .02 .3 1.3];
spec=[.192 .069 0;.253 -.084 0;.274 .119 0;.202 -.174 0;.22 .44 0; ...
    .275 1.74 0;.252 1.61 -1;.232 -1.35 1;.208 .76 1;.262 -.66 -1];
n=size(settings,1);rows=cell(n,size(spec,1));
for j=1:size(spec,1)
    [t,a]=wbr14_stop_fixture(p,b,base,spec(j,1),spec(j,2),5.2,spec(j,3));
    ref=wbr14_stop_metrics(a,b,t,w,"earlyLock");
    for i=1:n
        opt=w;opt.stop.lockSpeed=settings(i,1);
        opt.stop.lockWait=settings(i,2);opt.stop.holdVel=settings(i,3);
        r=wbr14_stop_metrics(a,b,t,opt,"lockTune");
        r.trial=j;r.index=i;r.lockSpeed=settings(i,1);r.wait=settings(i,2);r.vel=settings(i,3);
        r.deltaPeak=r.peakM-ref.peakM;
        r.deltaPitch=r.pitchDeg-ref.pitchDeg;
        r.deltaRoll=r.rollDeg-ref.rollDeg;
        r.accept=r.status=="ok" && r.outside+r.preOutside+r.measuredOutside==0 && ...
            r.hipSatMs+r.wheelSatMs==0 && isfinite(r.captureS) && isfinite(r.settleS) && ...
            r.deltaPitch<=.035 && r.deltaRoll<=.02 && r.deltaPeak<=.012 && ...
            r.tailSpeed<=.02 && r.settleS<=ref.settleS+.25;
        r.loss=r.deltaPeak/.015+.6*r.returnM/.015+.65*r.driftAfterM/.02 ...
            +.20*(r.pathM-r.peakM)/.04+.35*r.reverseV/.05+.38*(r.settleS-r.firstS) ...
            +.20*max(0,r.deltaPitch)/.02;
        rows{i,j}=r;
    end
    fprintf('Lock study %d/%d\n',j,size(spec,1));
end
screen=struct2table(vertcat(rows{:}));mat=@(x)reshape(x,n,[]);
ranked=screen(1:n,{'index','lockSpeed','wait','vel'});
ranked.passed=sum(mat(screen.accept),2);
ranked.maxDistanceCost=max(mat(screen.deltaPeak),[],2);
ranked.meanBack=mean(mat(screen.returnM),2);
ranked.meanDrift=mean(mat(screen.driftAfterM),2);
ranked.score=.75*mean(mat(screen.loss),2)+.25*max(mat(screen.loss),[],2);
ranked=sortrows(ranked,{'passed','score'},{'descend','ascend'});
disp(ranked);
assert(ranked.passed(1)==size(spec,1),'低速锁点试验无全部通过的候选');
winner=w;winner.stop.lockSpeed=ranked.lockSpeed(1);winner.stop.lockWait=ranked.wait(1);
winner.stop.holdVel=ranked.vel(1);
end
