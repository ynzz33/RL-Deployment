function check = wbr14_follow_hold()
% 独立复核已输出的第二轮候选，避免每次核对驻车都重复筛选。
p=wbr14_config();
d=load(fullfile(p.out,'results.mat'),'config','bank');
d.config.out=p.out;
assert(isequaln(d.config,p));
out=fullfile(p.out,'follow');
s=load(fullfile(out,'stage2bank.mat'),'o','ramp','C','chosen');
[b,~]=wbr14_follow_verify(p,d.bank,s.C,s.o);
steps=[.205 .235 .275 .285 .235];
methods=["Stock10","StockQR","Limited","QuarterPark"];
cases=cell(numel(methods),numel(steps));
for i=1:numel(steps)
    t=wbr14_drive_case(p,steps(i),double(i==5),6,7.6);
    t.name="still";
    if i==4
        t.name="high";
        t.x(11)=-.052;t.x(12)=.12;
    elseif i==5
        t.name="stop";
    end
    for j=1:numel(methods)
        method="StockQR"; gain=b; choice=s.ramp;
        if j<=2
            method=methods(j); gain=d.bank; choice=[];
        elseif j==4
            choice.park=.25;
        end
        [r,tr]=wbr14_sim(p,gain,t,method,2,choice);
        r.method=methods(j);r.level=steps(i);
        last=tr.time>=13;
        r.lastAbsSpeed=max(abs(tr.state(2,last)));
        r.lastRangeMm=1000*(max(tr.state(1,last))-min(tr.state(1,last)));
        r.finalPositionM=tr.state(1,end);
        r.endDisplacementM=tr.state(1,end)-tr.state(1,1+6400*(i==5));
        cases{j,i}=r;
    end
end
check=vertcat(cases{:});
writetable(check,fullfile(out,'hold14.csv'));
disp(check(:,{'test','level','method','endDisplacementM','lastAbsSpeed','lastRangeMm'}));
end
