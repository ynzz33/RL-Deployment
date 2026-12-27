function [summary,long,extra,traces] = wbr14_follow_trials(p,old,bank,o,ramp)
% 三类复核：首轮动作与惯量、正反向长平台、误差与重载边界。编号与首轮分开。
cases=wbr14_cases(p);
traces=struct;
base=wbr14_option(0,0,1,0,1,1);
justQ=base;
track=o; track.common=1; track.diff=1; track.support=0;
allCross=o; allCross.common=1; allCross.diff=1;
otherPark=o;
if o.park==1, otherPark.park=1/sqrt(bank.weights(1));else,otherPark.park=1;end
options={base,base,justQ,track,allCross,otherPark,o,ramp};
labels=["Stock10" "StockQR" "Weights" "Track" "AllCross" "OtherPark" "Follow" "Limited"];
part=cell(numel(p.sweep),1);
for j=1:numel(p.sweep)
    a=p; a.roll=p.sweep(j);
    if a.roll==p.roll, ix=1:8;else,ix=[1 2 7 8];end
    rows=cell(numel(cases),numel(ix));
    for k=1:numel(ix)
        id=ix(k);
        [bb,method]=design(id,bank,old);
        for i=1:numel(cases)
            [r,tr]=wbr14_sim(a,bb,cases(i),method,2,options{id});
            r.method=labels(id);
            r.forceStep=max(abs(diff(tr.req(5:6,:),1,2)),[],'all');
            r.wheelStep=max(abs(diff(tr.effective(1:2,:),1,2)),[],'all');
            r.lowSpeedLast=mean(abs(tr.state(2,end-199:end)));
            rows{i,k}=r;
            if a.roll==p.roll
                traces.(r.test).(r.method)=tr;
            end
        end
    end
    part{j}=vertcat(rows{:});
    fprintf('Normal suite Irest %.2f done\n',a.roll);
end
summary=vertcat(part{:});
% 额外检查：速度平台、撤杆后 3.6 s。速度权重单改组保留原位置/原腿角/原支撑力。
levels=[.205 .235 .275];
rows=cell(6,6); ix=[1 2 3 4 7 8];
for i=1:6
    h=levels(ceil(i/2));v=(-1)^(i+1);
    t=wbr14_drive_case(p,h,v,6,3.6);
    for j=1:numel(ix)
        id=ix(j);
        [bb,method]=design(id,bank,old);
        [r,tr]=wbr14_drive_metrics(p,bb,t,method,options{id});
        r.method=labels(id);
        rows{i,j}=r;
        traces.(sprintf('drive%d',i)).(r.method)=tr;
    end
end
long=vertcat(rows{:});
fprintf('Cruise/stop suite done\n');

% 末轮对象偏差独立于指令。合成误差用于压力测试，不是历史日志拟合。
rows=cell(2,7,4);ix=[1 2 7 8];
for inertiaID=1:2
    a=p; a.delay=1; a.springScale=.95; a.gravityScale=1.05;
    if inertiaID==1, a.roll=min(p.sweep); else, a.roll=max(p.sweep); end
    for i=1:7
        if i<=2
            t=wbr14_drive_case(p,.232,(-1)^i*.72,5.5,2.5);
            t.angleBias=[.017;.024]*(-1)^i;
            t.load(7,:)=60;
            t.name="disturb"+i;
        elseif i<=4
            t=cases(2*i+3);
            t.angleBias=[.021;-.014];
            t.load(7,:)=t.load(7,:)+25;
        elseif i==5
            t=wbr14_drive_case(p,.249,0,4,0);
            t.name="fast_reverse";
            t.speed(t.time>=.2 & t.time<1.2)=3;
            t.speed(t.time>=1.2 & t.time<2.2)=-3;
        elseif i==7
            t=wbr14_drive_case(p,.263,0,15,0);
            t.name="sustained_reverse";
            t.speed(t.time>=.25 & t.time<5.75)=-3;
            t.speed(t.time>=5.75 & t.time<11.25)=3;
        else
            % 带持续负载再卸载，观察位置误差恢复，无虚构实体堵转约束。
            t=wbr14_drive_case(p,.23,.65,5,2);
            t.load(1,t.time>=1 & t.time<1.8)=-40;
            t.name="release";
        end
        for j=1:numel(ix)
            id=ix(j);
            [bb,method]=design(id,bank,old);
            [r,tr]=wbr14_sim(a,bb,t,method,2,options{id});
            r.method=labels(id);
            r.peakSpeed=max(abs(tr.state(2,:)));
            r.finalSpeed=mean(abs(tr.state(2,end-199:end)));
            r.forceStep=max(abs(diff(tr.req(5:6,:),1,2)),[],'all');
            r.beforeV=nan; r.afterV=nan;
            if i==5 || i==7
                s=find(t.speed~=0,1);
                first=find(t.speed==t.speed(s),1,'last');
                last=find(t.speed~=0,1,'last');
                r.beforeV=mean(tr.state(2,first-99:first));
                r.afterV=mean(tr.state(2,last-99:last));
            end
            if i<=2
                r.endBias=mean(tr.state(2,5401:5900))-t.speed(5401);
            else
                r.endBias=nan;
            end
            rows{inertiaID,i,j}=r;
            if inertiaID==1, traces.("extra_"+t.name).(r.method)=tr;end
        end
    end
end
extra=vertcat(rows{:});
assert(all(summary.hipPeakNm<=p.hipLimit & summary.wheelPeakNm<=p.wheelLimit));
for i=[5 8 9 11]
    for k=[7 8]
        [~,ref]=wbr14_sim(p,bank,cases(i),"StockQR",4,options{k});
        delta=max(abs(traces.(cases(i).name).(labels(k)).state-ref.state),[],2);
        assert(delta(13)<1e-4 && delta(11)<1e-4 && delta(2)<1e-3);
    end
end
end

function [bb,method] = design(id,bank,old)
method="StockQR"; bb=bank;
if id<=2, bb=old;end
if id==1, method="Stock10";end
end
