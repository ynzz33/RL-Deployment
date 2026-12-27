function [low,checks]=wbr14_stop_edges(p,b,base,w)
% 锁点阈值上下、慢行、调度边缘。把超域标记和实际速度保留下来。
% 三档正反对称，另外检查较低/较高机身的快速松杆和非对称腿角误差。
[h,v]=ndgrid([.188 .242 .282],[.075 -.075 .125 -.125 .32 -.32 .63 -.63]);
spec=[h(:) v(:) zeros(numel(h),1);.186 2.9 0;.186 -2.9 0;.286 2.9 0;.286 -2.9 0; ...
    .213 .58 1;.274 -.58 -1;.201 -2.63 1;.278 2.63 -1];
rows=cell(size(spec,1),2); methods=["R2" "R3"]; opts={base,w};
for j=1:size(spec,1)
    [t,a]=wbr14_stop_fixture(p,b,base,spec(j,1),spec(j,2),6.5,spec(j,3));
    if j>28
        % 从松杆起改变左右腿测角误差与纵向外力，不用该误差调整线性表。
        t.angleBias=[.017;-.013]*spec(j,3);
        t.load(1,151:210)=sign(spec(j,2))*25;
    end
    for i=1:2
        r=wbr14_stop_metrics(a,b,t,opts{i},methods(i));
        r.caseId=j; rows{j,i}=r;
    end
    if mod(j,8)==0, fprintf('Slow and edge stops %d/%d\n',j,size(spec,1));end
end
low=struct2table(vertcat(rows{:}));
% 从二轮归档独立复算。分别检查无新控制和未到激活时间两种情况。
file=load(fullfile(p.out,'follow','data.mat'),'traces');
cases=wbr14_cases(p); pending=w;pending.stop.start=inf;
rows=cell(numel(cases),1);
for i=1:numel(cases)
    t=cases(i); ref=file.traces.(t.name).Limited;
    [~,original]=wbr14_sim(p,b,t,"StockQR",2,base);
    [~,inactive]=wbr14_sim(p,b,t,"StockQR",2,pending);
    match=true;
    for field=["state" "effective" "req" "ref" "sat" "error" "command"]
        match=match && isequaln(original.(field),ref.(field)) ...
            && isequaln(inactive.(field),ref.(field));
    end
    assert(match,'二轮基准或未激活路径发生变化');
    rows{i}=table(t.name,numel(t.time),match,'VariableNames',{'name','ticks','identical'});
end
checks=vertcat(rows{:});
end
