function [option,screen] = wbr14_follow_ramp(p,bank,o,window)
% 探索性速度参考试验。仍对外部速度指令评分，短窗未实际反向计入代价。
% 有限位移误差含满杆参考偏移；若脱离模型或表域，整组标记为不可用。
if nargin<4,window=false;end
if window==2
    [rates,times]=ndgrid([.45 .55 .65 .75 .85],[.85 .95 1.05 1.15]);
elseif window==1
    [rates,times]=ndgrid([.18 .25 .35 .45 .55 .70 .85 1.0],[0 .1 .2]);
else
    [rates,times]=ndgrid([1.5 2.5 3 3.5 4 4.5 5 6 8],[0 .3 .6 .9]);
end
accel=rates(:); lead=times(:); n=numel(accel);
rows=cell(n,4);
for i=1:4
    a=p;
    if i<=2
        t=wbr14_drive_case(p,.21+.012*i,0,4.8,0);
        t.speed(t.time>=.2 & t.time<1.4)=(-1)^i*3;
        t.speed(t.time>=1.4 & t.time<2.6)=-(-1)^i*3;
        a.delay=1;
        if i==1, a.roll=min(p.sweep); else, a.roll=max(p.sweep); end
    elseif i==3
        t=wbr14_drive_case(p,.246,0,4.8,0);
        t.speed(t.time>=.15 & t.time<2.5)=1.25;
    else
        t=wbr14_drive_case(p,.232,0,13.2,0);
        t.speed(t.time>=.2 & t.time<5.2)=3;
        t.speed(t.time>=5.2 & t.time<10.2)=-3;
    end
    for j=1:n
        candidate=parameters(o,accel(j),lead(j),window);
        [r,tr]=wbr14_sim(a,bank,t,"StockQR",2,candidate);
        r.motion=i; r.setting=accel(j); r.lead=candidate.lead;
        r.brake=nan;
        if window==2, r.brake=lead(j); end
        r.maxAngle=max(abs(tr.state([5 7],:)),[],'all');
        r.stepWheel=max(abs(diff(tr.effective(1:2,:),1,2)),[],'all');
        r.endAbsV=mean(abs(tr.state(2,end-199:end)));
        r.lastRun=0; r.firstRun=0; r.turned=true;
        if i~=3
            start=find(t.speed~=0,1);
            before=find(t.speed==t.speed(start),1,'last');
            after=find(t.speed~=0,1,'last');
            r.firstRun=sign(t.speed(before))*mean(tr.state(2,before-99:before));
            r.lastRun=sign(t.speed(after))*mean(tr.state(2,after-99:after));
            r.turned=r.firstRun>.1 && r.lastRun>.1;
        end
        r.score=(r.vxRMS/1.2)^2+(r.endAbsV/.12)^2+(r.pitchPeakdeg/1.8)^2 ...
            +(r.postTravelM/.90)^2+(r.stepWheel/4)^2+.04*r.wheelSatMs+2*~r.turned;
        if i==4
            r.score=r.score+((3-r.firstRun)/.15)^2+((3-r.lastRun)/.15)^2;
        end
        r.criteria=r.turned && (i~=4 || min(r.firstRun,r.lastRun)>2.8);
        if r.status~="ok" || r.outsideAngleMs+r.outsideLengthMs>0 || r.hipSatMs>0 || ~isfinite(r.score)
            r.score=inf;
        end
        rows{j,i}=r;
    end
    fprintf('Rate screen %d/4\n',i);
end
screen=vertcat(rows{:});
loss=reshape(screen.score,n,4);
score=.5*max(loss,[],2)+.5*mean(loss,2);
screen.totalScore=repmat(score,4,1);
% 只有实际双向换向且长平台末速合格才允许入选；若都不满足，保留分数供分析。
pass=all(reshape(screen.criteria,n,4),2);
screen.passed=repmat(pass & isfinite(score),4,1);
% 仅离线复筛：给 ±0.40 rad 插值域留下 10% 角度余量。不会裁剪实体状态或力矩。
reserve=max(reshape(screen.maxAngle,n,4),[],2)<=.9*bank.angle(end);
screen.hasReserve=repmat(reserve,4,1);
if window==2, score(~pass | ~reserve)=inf; end
[~,idx]=min(score);
option=parameters(o,accel(idx),lead(idx),window);
fprintf('Window=%d setting %.2f, lead %.2f s, score %.4f, in domain %d/%d\n', ...
    window,accel(idx),option.lead,score(idx),nnz(isfinite(score)),n);
if all(~isfinite(score))
    warning('No candidate satisfied the screen'); option=[];
end
end

function t=parameters(o,x,lead,window)
t=o; t.lead=lead;
if window
    t.window=x;
    if window==2, t.brake=lead; t.lead=0;end
    t.lag=.65+3*t.lead;
else
    t.accel=x;
    t.lag=max(1.5,3*lead+.45);
end
end
