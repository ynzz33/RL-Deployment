function [option,b,tableAll,ranking] = wbr14_stop_tune(p,b,base,w)
% 用 4 组制动姿态权重（含原值）和 4 组角度/减速参数复核。保留 Q1,Q2、全 14 态反馈。
d=load(fullfile(p.out,'results.mat'),'tuned');
scales=[1 1;2 1;4 2;8 4];
for k=2:size(scales,1)
    q=d.tuned; q.Q(9,9)=q.Q(9,9)*scales(k,1); q.Q(10,10)=q.Q(10,10)*scales(k,2);
    tmp=wbr14_follow_bank(p,q,b.weights,false);
    b.K(:,:,4+k)=tmp.K;
    fprintf('Computed braking pitch gains %d/4\n',k);
end
params=[w.stop.cap w.stop.swing w.stop.speedGain;1.18 .391 1.55;1.24 .39 1.62;1.13 .38 1.43];
% 与初筛分离，正反方向都有全速、常速、小速度组合。
spec=[.204 .70 0;.263 -.72 0;.224 1.25 1;.267 -1.4 -1; ...
    .206 2.55 -1;.277 -2.66 1;.235 3 0;.245 -3 0];
n=size(scales,1)*size(params,1);
rows=cell(n,size(spec,1));
for j=1:size(spec,1)
    [t,a]=wbr14_stop_fixture(p,b,base,spec(j,1),spec(j,2),3.6,spec(j,3));
    ref=wbr14_stop_metrics(a,b,t,base,"R2");
    assert(ref.status=="ok" && ref.outside==0);
    for i=1:n
        [k,l]=ind2sub([size(scales,1),size(params,1)],i);
        o=w;
        o.stop.cap=params(l,1);o.stop.swing=params(l,2);o.stop.speedGain=params(l,3);
        o.stop.bankPage=4+k;
        if k==1,o.stop.bankPage=0;end
        r=wbr14_stop_metrics(a,b,t,o,"brakeTune");
        r.index=i;r.pitchQ=scales(k,1);r.pitchRateQ=scales(k,2);r.cap=o.stop.cap;
        r.swing=o.stop.swing;r.speedGain=o.stop.speedGain;
        r.refPeak=ref.peakM; r.refPitch=ref.pitchDeg;r.refRoll=ref.rollDeg;
        r.distance=r.peakM/ref.peakM;
        r.pitchDelta=r.pitchDeg-ref.pitchDeg;
        r.rollDelta=r.rollDeg-ref.rollDeg;
        r.loss=r.distance+.15*r.returnM/(.10+ref.peakM)+.1*max(0,r.pitchDelta)/.05 ...
            +.15*max(0,r.rollDelta)/.05+.1*r.pitchDeg+.03*r.reverseV;
        r.accept=r.status=="ok" && r.outside==0 && r.hipSatMs==0 && ...
            r.wheelSatMs<=ref.wheelSatMs && r.pitchDelta<=.06 && r.rollDelta<=.05 && ...
            isfinite(r.firstS) && r.tailSpeed<.08 && r.returnM<.15;
        rows{i,j}=r;
    end
    fprintf('Brake tuning %d/%d\n',j,size(spec,1));
end
tableAll=struct2table(vertcat(rows{:}));
mat=@(v) reshape(v,n,[]);
ranking=tableAll(1:n,{'index','pitchQ','pitchRateQ','cap','swing','speedGain'});
ranking.meanRatio=mean(mat(tableAll.distance),2);
ranking.worst=max(mat(tableAll.distance),[],2);
ranking.pitchIncrease=max(mat(tableAll.pitchDelta),[],2);
ranking.rollIncrease=max(mat(tableAll.rollDelta),[],2);
ranking.score=.65*mean(mat(tableAll.loss),2)+.35*max(mat(tableAll.loss),[],2);
ranking.passed=sum(mat(tableAll.accept),2);
ranking=sortrows(ranking,{'passed','score'},{'descend','ascend'});
disp(ranking(1:4,:));
option=w;
option.stop.cap=ranking.cap(1);
option.stop.swing=ranking.swing(1);
option.stop.speedGain=ranking.speedGain(1);
k=mod(ranking.index(1)-1,size(scales,1))+1;
option.stop.bankPage=0;
if k>1
    b.K(:,:,6)=b.K(:,:,4+k);
    option.stop.bankPage=6;
end
b.K=b.K(:,:,1:6);
option.stop.pitchQ=scales(k,1); option.stop.pitchRateQ=scales(k,2);
end
