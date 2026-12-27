function [tableFit,report] = wbr14_park_study()
% 可选诊断。只用三个静置工况估计位置参考修正，另外三档、恢复、松杆和误差工况独立验证。
% 模型预测的驻车参考不能替代实车的角度标定。
p=wbr14_config();
d=load(fullfile(p.out,'results.mat'),'config','bank');
d.config.out=p.out;
assert(isequaln(d.config,p));
out=fullfile(p.out,'follow');
s=load(fullfile(out,'stage2bank.mat'),'o','ramp','C');
bank=s.C; bank.K=d.bank.K; bank.K(:,:,4)=s.C.K;
levels=[.19 .24 .29]'; shift=zeros(3,1);
for j=1:3
    t=wbr14_drive_case(p,levels(j),0,9,0);
    [r,tr]=wbr14_sim(p,bank,t,"StockQR",2,s.ramp);
    assert(r.status=="ok" && r.outsideAngleMs+r.outsideLengthMs==0);
    assert(max(abs(tr.state(2,end-499:end)))<5e-4);
    % s 不进入实体动力学，改变停车位置参考能等量平移已锁点的稳态位置。
    shift(j)=-mean(tr.state(1,end-499:end));
end
reference=.17+shift;
tableFit=table(levels,shift,reference,'VariableNames',{'rampHeight','shiftM','refM'});
writetable(tableFit,fullfile(out,'park_table.csv'));
disp(tableFit);
controls={s.ramp,s.ramp};
controls{2}.parkFit=shift;
methods=["Limited" "ParkFit"];
testH=[.205 .235 .275 .285 .235];
trial=cell(2,5,3);
for i=1:5
    t=wbr14_drive_case(p,testH(i),double(i==5),6,7.6);
    t.name="still";
    if i==4
        t.name="high"; t.x([11 12])=[-.052;.12];
    elseif i==5
        t.name="stop";
    end
    for j=1:3
        actual=p; test=t;
        if j>1
            if j==2,actual.roll=min(p.sweep);else,actual.roll=max(p.sweep);end
            test.angleBias=(-1)^j*[.015;.021];
            test.load(7,:)=50;
            actual.delay=1;
            actual.springScale=.95;actual.gravityScale=1.05;
        end
        for k=1:2
            [r,tr]=wbr14_sim(actual,bank,test,"StockQR",2,controls{k});
            r.method=methods(k); r.level=testH(i); r.condition=j;
            last=tr.time>=13;
            r.lastAbsSpeed=max(abs(tr.state(2,last)));
            r.finalPositionM=tr.state(1,end);
            r.endDisplacementM=tr.state(1,end)-tr.state(1,1+6400*(i==5));
            trial{k,i,j}=r;
        end
    end
    fprintf('Parking check %d/5\n',i);
end
report=vertcat(trial{:});
writetable(report,fullfile(out,'park.csv'));
disp(report(report.condition==1,{'test','level','method','postTravelM','endDisplacementM','lastAbsSpeed'}));
end
