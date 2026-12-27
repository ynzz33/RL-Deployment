function [winner,screen,ranked] = wbr14_stop_brake(p,b,base,option)
% 同一入场快照配对。制动窗口、低速增益、初始建立时间、姿态余量。
% 选择标准先检查越域/姿态与有效制动，再平衡最差/平均距离与回退。
spec=[.199 .88 0;.224 -1.12 1;.266 1.38 0;.254 -2.10 0; ...
      .196 -2.75 -1;.279 2.84 1];
[cap,gain,rise,blend]=ndgrid([1.04 1.13 1.22],[1.15 1.42 1.7],[0 .04],[.16 .32]);
n=numel(cap); rows=cell(n,size(spec,1));
for j=1:size(spec,1)
    [t,a]=wbr14_stop_fixture(p,b,base,spec(j,1),spec(j,2),3.6,spec(j,3));
    ref=wbr14_stop_metrics(a,b,t,base,"R2");
    assert(ref.status=="ok" && ref.outside==0 && ref.preOutside==0,'基准制动工况超域');
    for i=1:n
        o=option;
        o.stop.cap=cap(i); o.stop.speedGain=gain(i); o.stop.rise=rise(i);o.stop.blend=blend(i);
        r=wbr14_stop_metrics(a,b,t,o,"brake");
        r.cap=cap(i);r.gainV=gain(i);r.rise=rise(i);r.blend=blend(i);
        r.refPeak=ref.peakM;r.refPitch=ref.pitchDeg;r.refRoll=ref.rollDeg;
        r.distance=r.peakM/ref.peakM;
        r.pitchDelta=r.pitchDeg-ref.pitchDeg;
        r.rollDelta=r.rollDeg-ref.rollDeg;
        r.loss=r.distance+.20*r.returnM/(.10+ref.peakM)+.035*r.reverseV ...
            +.15*max(0,r.pitchDelta)/.1+.15*max(0,r.rollDelta)/.05;
        r.accept=r.status=="ok" && r.outside==0 && r.hipSatMs==0 && ...
            r.wheelSatMs<=ref.wheelSatMs && r.pitchDelta<=.10 && r.rollDelta<=.05 && ...
            isfinite(r.firstS) && r.tailSpeed<.08 && r.returnM<.15;
        rows{i,j}=r;
    end
    fprintf('Brake screen %d/%d, entry %.3f m/s, R2 %.3f m, pitch %.3f deg\n', ...
        j,size(spec,1),ref.entryV,ref.peakM,ref.pitchDeg);
end
screen=struct2table(vertcat(rows{:}));
mat=@(v) reshape(v,n,[]);
avg=mean(mat(screen.loss),2); worst=max(mat(screen.loss),[],2);
ranked=table(cap(:),gain(:),rise(:),blend(:),.7*avg+.3*worst, ...
    mean(mat(screen.distance),2),max(mat(screen.distance),[],2), ...
    max(mat(screen.pitchDelta),[],2),max(mat(screen.rollDelta),[],2), ...
    sum(mat(screen.accept),2),'VariableNames',{'cap','speedGain','rise','blend','score', ...
    'meanRatio','worstRatio','pitchIncrease','rollIncrease','passed'});
ranked=sortrows(ranked,{'passed','score'},{'descend','ascend'});
disp(ranked(1:4,:));
winner=option;
winner.stop.cap=ranked.cap(1);winner.stop.speedGain=ranked.speedGain(1);
winner.stop.rise=ranked.rise(1);winner.stop.blend=ranked.blend(1);
end
