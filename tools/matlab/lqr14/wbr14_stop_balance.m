function [opt,bank,scan,ranking] = wbr14_stop_balance(p,b,base,w)
% 额外姿态复筛。专门检查刹车时横滚与长腿回摆，不改变行驶和驻车的 K。
D=load(fullfile(p.out,'results.mat'),'tuned');
scales=[1 1;2 1;4 2;8 2];
K=cell(4,1);
if w.stop.bankPage>0, K{1}=b.K(:,:,w.stop.bankPage);else,K{1}=b.K(:,:,4);end
for i=2:4
    q=D.tuned;
    q.Q(9,9)=q.Q(9,9)*w.stop.pitchQ;
    q.Q(10,10)=q.Q(10,10)*w.stop.pitchRateQ;
    q.Q(11,11)=q.Q(11,11)*scales(i,1);q.Q(12,12)=q.Q(12,12)*scales(i,2);
    tmp=wbr14_follow_bank(p,q,b.weights,false);
    K{i}=tmp.K;
    fprintf('Roll K %d/4\n',i);
end
% 两个转弯方向、单侧扰动以及初始俯仰和横滚。纵速压力覆盖低/中/高腿。
cases=[.204 1.3 .65 0;.271 -1.3 -.55 0;.238 2.2 0 1;.28 -2.35 0 -1; ...
    .212 -2.9 0 -1;.265 2.94 0 1;.219 .92 0 0;.27 1.08 0 0];
angles=[w.stop.swing .37];
rows=cell(8,size(cases,1));
bank=b;
for j=1:size(cases,1)
    [t,a]=wbr14_stop_fixture(p,b,base,cases(j,1),cases(j,2),3.8,cases(j,4));
    if j<=2
        % 转向姿态从同一段历史恢复，松杆后同时请求偏航零速。
        pre=wbr14_drive_case(p,cases(j,1),cases(j,2),6,0);pre.snapshot=true;
        pre.yaw(end-1200:end)=cases(j,3);
        [~,pr]=wbr14_sim(a,b,pre,"StockQR",2,base); t.initial=pr.final;
    elseif j==3 || j==4
        t.load(6,1:100)=(-1)^j*4;
    elseif j==7 || j==8
        t.initial.x(11)=(-1)^j*.015;
        t.initial.x(9)=(-1)^j*.002;
    end
    ref=wbr14_stop_metrics(a,b,t,base,"R2");
    for i=1:8
        [id,z]=ind2sub([4 2],i);
        bank.K(:,:,6)=K{id};
        c=w;c.stop.bankPage=6;c.stop.swing=angles(z);
        r=wbr14_stop_metrics(a,bank,t,c,"poseScan");
        r.index=i;r.rollQ=scales(id,1);r.rateQ=scales(id,2);r.swing=angles(z);
        r.refPeak=ref.peakM;r.refPitch=ref.pitchDeg;r.refRoll=ref.rollDeg;
        r.distance=r.peakM/ref.peakM;
        r.loss=r.distance+.22*r.pitchRMSdeg/max(.1,ref.pitchRMSdeg)+ ...
            .3*r.rollRMSdeg/max(.025,ref.rollRMSdeg)+.05*r.returnM/.05;
        r.accept=r.status=="ok" && r.outside==0 && r.hipSatMs==0 && ...
            r.swingRad<=.395 && r.pitchDeg<=ref.pitchDeg+.08 && r.rollDeg<=ref.rollDeg+.04 && ...
            isfinite(r.firstS) && r.tailSpeed<.085;
        rows{i,j}=r;
    end
    fprintf('Roll screen %d/8\n',j);
end
scan=struct2table(vertcat(rows{:}));mat=@(v) reshape(v,8,[]);
ranking=scan(1:8,{'index','rollQ','rateQ','swing'});
ranking.passed=sum(mat(scan.accept),2);
ranking.worstAngle=max(mat(scan.swingRad),[],2);
ranking.score=.65*mean(mat(scan.loss),2)+.35*max(mat(scan.loss),[],2);
ranking=sortrows(ranking,{'passed','score'},{'descend','ascend'});
disp(ranking);
id=1+mod(ranking.index(1)-1,4);
opt=w;opt.stop.swing=ranking.swing(1);opt.stop.bankPage=6;
opt.stop.rollQ=scales(id,1);opt.stop.rollRateQ=scales(id,2);
bank.K(:,:,6)=K{id};
end
