function [o,support,feedback] = wbr14_follow_select(p,bank,lead)
% 仅作候选选择。竖向负载与腿角误差为独立假设，不按实体日志反拟合。
% 原配平的角度参考保留 100%。轴向改变仅作用于模型静态力和原前馈之间的差。
fractions=[0 .25 .5 .75 1];
d=cell(numel(fractions),9);
for j=1:numel(fractions)
    o=wbr14_option(1,lead,1,fractions(j),1,1);
    for i=1:9
        levels=[.194 .244 .277]; forces=[0 45 90];
        h=levels(1+mod(i-1,3)); F=forces(ceil(i/3));
        t=wbr14_drive_case(p,h,0,1.1,0);
        t.load(7,:)=F;
        r=wbr14_sim(p,bank,t,"StockQR",2,o);
        r.fraction=fractions(j); r.level=h; r.forceN=F;
        r.score=r.heightRMSmm+abs(r.finalHeightBiasMm)+.02*r.outsideLengthMs;
        if r.status~="ok",r.score=inf;end
        d{j,i}=r;
    end
end
support=vertcat(d{:});
score=reshape(support.score,numel(fractions),[]);
score=.5*max(score,[],2)+.5*mean(score,2);
assert(any(isfinite(score)));
[~,j]=min(score); share=fractions(j);
support.totalScore=repmat(score,9,1);
fprintf('Static force fraction %.2f. Scores: ',share); fprintf('%.3f ',score);fprintf('\n');

% 共模升降和差模横滚一起搜索。保留双向交叉作用，零反馈只作诊断。
[c,g]=ndgrid([0 .125 .25 .5 1],[.25 .5 1]);
n=numel(c);
rows=cell(n,4);
for i=1:4
    a=p;
    t=wbr14_drive_case(p,.222,0,1.7,0);
    s=t.time;
    if i==1
        t.speed(s>=.12 & s<.78)=1.15;
        t.speed(s>=.78 & s<1.42)=-1.15;
    elseif i==2
        t.speed(s>=.1 & s<1.48)=-.85;
        t.yaw(s>=.3 & s<1.1)=-.75;
        t.height=t.height+[.016*(1-cos(4*s));.064*sin(4*s)];
        t.command=t.height(1,:);
        a.delay=1;
    elseif i==3
        t.x([5 7 11])=[-.082 .052 -.04];
        t.load(6,s>=.55 & s<.62)=-6;
        t.load(7,:)=42;
        a.roll=max(p.sweep);
    else
        t.angleBias=[.015;-.012];
        t.speed(s>=.12 & s<1.4)=.90;
        t.load(1,s>=.6 & s<.7)=42;
        t.load(7,:)=76;
        a.roll=min(p.sweep);
    end
    for j=1:n
        o=wbr14_option(1,lead,1,share,c(j),g(j));
        [r,tr]=wbr14_sim(a,bank,t,"StockQR",2,o);
        r.common=c(j);r.diff=g(j);r.scenario=i;
        r.stepForce=max(abs(diff(tr.req(5:6,:),1,2)),[],'all');
        r.score=r.heightRMSmm/10+r.pitchRMSdeg/.25+r.rollRMSdeg/.5+ ...
            r.vxRMS/.5+r.stepForce/80+.02*(r.wheelSatMs+r.hipSatMs+r.outsideAngleMs+r.outsideLengthMs);
        if r.status~="ok",r.score=inf;end
        rows{j,i}=r;
    end
end
feedback=vertcat(rows{:});
score=reshape(feedback.score,n,[]);
score=.5*max(score,[],2)+.5*mean(score,2);
feedback.totalScore=repmat(score,4,1);
% 若差别在 0.5% 内优先保留更多交叉反馈，避免仅凭积分误差选中极端值。
assert(any(isfinite(score)));
candidates=find(score<=min(score)*1.005);
[~,idx]=max(c(candidates)+g(candidates));
j=candidates(idx);
o=wbr14_option(1,lead,1,share,c(j),g(j));
fprintf('Fore/aft to axial: common=%.3f diff=%.3f\n',c(j),g(j));
end
