function [winner,screen,ranked]=wbr14_stop_onset(p,b,base,w)
% 松杆首拍的力矩阶跃可能提高瞬时角速度。用毫秒级速度窗口建立时间复核。
spec=[.195 .85 0;.216 -1.02 0;.266 1.17 0;.231 2.93 0;.282 -2.98 0; ...
    .23 2.65 -1;.21 -1.08 1;.258 .38 0];
rises=[0 .004 .008 .012 .016 .02 .03];n=numel(rises);
rows=cell(n,size(spec,1));
for j=1:size(spec,1)
    [t,a]=wbr14_stop_fixture(p,b,base,spec(j,1),spec(j,2),3.8,spec(j,3));
    ref=wbr14_stop_metrics(a,b,t,w,"instant");
    for i=1:n
        opt=w;opt.stop.rise=rises(i);
        [r,tr]=wbr14_stop_metrics(a,b,t,opt,"onset");
        r.trial=j;r.rise=rises(i);
        torque=[t.initial.last(1:2) tr.effective(1:2,1:100)];
        r.stepNm=max(abs(diff(torque,1,2)),[],'all');
        r.deltaPeak=r.peakM-ref.peakM;
        r.rateRatio=r.pitchRateDeg/ref.pitchRateDeg;
        r.accept=r.status=="ok" && r.outside+r.preOutside+r.measuredOutside==0 && ...
            r.hipSatMs+r.wheelSatMs==0 && isfinite(r.captureS) && isfinite(r.settleS) && ...
            r.pitchDeg<=ref.pitchDeg+.02 && r.rollDeg<=ref.rollDeg+.02 && ...
            r.deltaPeak<=.025 && r.rateRatio<=1.05 && r.settleS<=ref.settleS+.15;
        r.loss=.35*r.deltaPeak/.025+.40*r.stepNm/p.wheelLimit+.40*r.rateRatio ...
            +.25*r.pitchDeg/max(.05,ref.pitchDeg);
        rows{i,j}=r;
    end
    fprintf('Brake onset %d/%d\n',j,size(spec,1));
end
screen=struct2table(vertcat(rows{:}));mat=@(x)reshape(x,n,[]);
ranked=table(rises(:),sum(mat(screen.accept),2),mean(mat(screen.deltaPeak),2), ...
    max(mat(screen.deltaPeak),[],2),mean(mat(screen.rateRatio),2),max(mat(screen.stepNm),[],2), ...
    .65*mean(mat(screen.loss),2)+.35*max(mat(screen.loss),[],2), ...
    'VariableNames',{'rise','passed','meanCostM','maxCostM','rateRatio','maxStepNm','score'});
% 姿态优先，要求在距离代价约束内，8 段角速度峰值的平均比值减小至少 10%。
% 另限各段前 100 ms 中最大单拍轮矩变化至 1 N·m。均为离线比较准则。
ranked.pose=ranked.rateRatio<=.9 & ranked.maxStepNm<=1;
ranked=sortrows(ranked,{'passed','pose','score'},{'descend','descend','ascend'});
disp(ranked);
assert(ranked.passed(1)==size(spec,1) && ranked.pose(1),'制动渐入筛选未通过');
winner=w;winner.stop.rise=ranked.rise(1);
end
