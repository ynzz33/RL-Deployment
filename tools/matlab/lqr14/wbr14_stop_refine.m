function [winner,screen,ranked]=wbr14_stop_refine(p,b,base,w)
% 第一次静置筛选的最优位置比例在上边界。加入低速速度反馈，同时测锁点前后回摆。
% 低速权重仅改变锁住后的速度列，不改变普通减速分支和机械模型。
[kp,ratio,vel]=ndgrid([w.stop.gain 4.2 5.5 7],[w.stop.integral/w.stop.gain .75],[1 1.25 1.5]);
ki=kp.*ratio;
spec=[.194 0 -1;.224 0 1;.274 0 -1;.265 .48 0;.216 -1.25 0; ...
    .27 1.48 -1;.224 -1.73 1;.243 .8 1;.246 0 0];
n=numel(kp); rows=cell(n,size(spec,1));
for j=1:size(spec,1)
    [t,a]=wbr14_stop_fixture(p,b,base,spec(j,1),spec(j,2),5.7,spec(j,3));
    if j==9
        t.load(1,901:1000)=-32; t.load(6,901:1000)=3;
    end
    ref=wbr14_stop_metrics(a,b,t,w,"pose");
    for i=1:n
        q=w;q.stop.gain=kp(i);q.stop.integral=ki(i);q.stop.holdVel=vel(i);
        r=wbr14_stop_metrics(a,b,t,q,"holdTune");
        r.kp=kp(i);r.ki=ki(i);r.vel=vel(i);r.trial=j;
        if t.request==0
            r.loss=r.peakM/.045+abs(r.finalM)/.009+r.pathM/.30+r.tailSpeed/.02;
        else
            r.loss=.35*r.peakM/ref.peakM+.55*r.driftAfterM/.035+.25*r.reverseV/.06 ...
                +.25*r.returnM/.03+.35*(r.settleS-r.firstS)+r.tailSpeed/.02;
        end
        r.accept=r.status=="ok" && r.outside+r.preOutside==0 && isfinite(r.loss) ...
            && isfinite(r.captureS) && r.pitchDeg<=ref.pitchDeg+.04 ...
            && r.rollDeg<=ref.rollDeg+.03 && r.wheelSatMs+r.hipSatMs==0 ...
            && r.peakM<=ref.peakM+.008 && r.tailSpeed<=.020;
        rows{i,j}=r;
    end
    fprintf('Hold refinement %d/%d\n',j,size(spec,1));
end
screen=struct2table(vertcat(rows{:}));
mat=@(x)reshape(x,n,[]);
loss=mat(screen.loss);
ranked=table(kp(:),ki(:),vel(:),sum(mat(screen.accept),2), ...
    .5*max(loss,[],2)+.5*mean(loss,2),max(mat(screen.driftAfterM),[],2), ...
    max(mat(screen.tailSpeed),[],2),'VariableNames',{'kp','ki','vel','passed','score','drift','tail'});
ranked=sortrows(ranked,{'passed','score'},{'descend','ascend'});
disp(ranked(1:5,:));
assert(ranked.passed(1)==size(spec,1),'驻车复筛无合格候选');
winner=w;
winner.stop.gain=ranked.kp(1);winner.stop.integral=ranked.ki(1);winner.stop.holdVel=ranked.vel(1);
end
