function [option,screen,ranked]=wbr14_stop_reserve(p,b,base,w)
% 纵向速度与测角误差相反时，实体腿比调度输入摆得更远。单独留 0.02 rad 检查余量。
% 这里的筛选上限只评价仿真，不截断真实测量、几何和执行。
choices=unique([.36 .37 .375 .38 .385 w.stop.swing]);
cases=[.202 2.94 -1;.245 2.75 -1;.276 2.90 -1;.263 -2.94 1;.216 -2.72 1; ...
    .246 2.95 0;.282 -2.45 0];
n=numel(choices);rows=cell(n,size(cases,1));
for j=1:size(cases,1)
    [t,a]=wbr14_stop_fixture(p,b,base,cases(j,1),cases(j,2),4.2,cases(j,3));
    ref=wbr14_stop_metrics(a,b,t,base,"R2");
    for i=1:n
        q=w;q.stop.swing=choices(i);
        r=wbr14_stop_metrics(a,b,t,q,"reserve");
        r.swing=choices(i);r.trial=j;r.refPeak=ref.peakM;
        r.pitchDelta=r.pitchDeg-ref.pitchDeg; r.rollDelta=r.rollDeg-ref.rollDeg;
        r.accept=r.status=="ok" && r.preOutside+r.outside+r.measuredOutside==0 && ...
            r.wheelSatMs+r.hipSatMs==0 && isfinite(r.captureS) && r.tailSpeed<.05 && ...
            max(r.swingRad,r.measuredSwing)<=.38 && r.pitchDelta<.06 && r.rollDelta<.03;
        rows{i,j}=r;
    end
    fprintf('Angle reserve %d/%d\n',j,size(cases,1));
end
screen=struct2table(vertcat(rows{:}));mat=@(x)reshape(x,n,[]);
ranked=table(choices(:),sum(mat(screen.accept),2),max(mat(screen.swingRad),[],2), ...
    max(mat(screen.measuredSwing),[],2),mean(mat(screen.peakM./screen.refPeak),2), ...
    max(mat(screen.pitchDelta),[],2),max(mat(screen.rollDelta),[],2), ...
    'VariableNames',{'swing','passed','worstAngle','worstRead','ratio','pitchDelta','rollDelta'});
ranked=sortrows(ranked,{'passed','ratio'},{'descend','ascend'});
disp(ranked);
option=w;option.stop.swing=ranked.swing(1);
end
