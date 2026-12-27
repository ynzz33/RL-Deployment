function report=wbr14_j2_tune_test()
% 单线程执行共享局部回放，并在相同窗口逐拍复核回摆、锁点与饱和。
[report,configs]=wbr14_j2_tune();
[p,bank,folder,X,starts,keys]=wbr14_j2_data();
out=fullfile(folder,'05_联合调参');
events=readtable(fullfile(folder,'..','20261227_5800H_LQR14_联合低权重',...
    '实车反馈与驻车复核','paired-parking.csv'),'TextType','string');
extra=cell(height(report),1);
for name=unique(report.event,'stable')'
    e=events(events.id==name,:);
    group=find(keys==extractBefore(name,2));
    idx=starts(group)+(e.startIndex:e.endIndex);
    assert(e.startIndex>0 && idx(end)<starts(group+1) && numel(idx)==e.ticks);
    Y=X(:,idx);
    before=X(:,idx(1)-1);
    assert(any(before([16 18])~=0) && ~any(Y([16 18],:),'all'));
    track=prepare_track(Y,bank,p);
    for k=find(report.event==name)'
        r=report(k,:);
        c=configs([configs.name]==r.mode);
        assert(r.ticks==e.ticks && ismember(r.hipDelay,[0 6]));
        extra{k}=check_trace(Y,before,track,p,c,r);
    end
end
report=[report vertcat(extra{:})];
writetable(report,fullfile(out,'checked.csv'));
disp(report(report.primary & report.hipDelay==0,{'event','mode','posSpan','posReturn',...
    'lockSpan','endError','yawSpan','yawReturn','wheelSat','hipSat'}));
end

function t=prepare_track(Y,bank,p)
% 用记录复算基准输入，不从候选轨迹重新调度 K。每 20 拍更新局部模型。
n=size(Y,2);
t.K=zeros(6,14,n);
t.u=zeros(6,n);
t.A=zeros(14,14,ceil(n/20));
t.B=zeros(14,6,ceil(n/20));
historical=wbr14_j2_options("J1");
for i=1:n
    row=Y(:,i);
    K=wbr14_lookup(bank,row(29:30),row([5 7]),1);
    t.K(:,:,i)=K;
    [raw,u,hip]=wbr14_j2_step(row,K,historical,[],p);
    assert(max(abs([raw;u(1:2);hip]-row(49:60)))<1e-4);
    t.u(:,i)=u;
    if mod(i-1,20)==0
        j=ceil(i/20);
        m=wbr14_linear(row(1:14),u,p);
        t.A(:,:,j)=m.Ad;
        t.B(:,:,j)=m.Bd;
    end
end
end

function result=check_trace(Y,before,t,p,c,r)
% 仅限 MergedP 外环。该分支不使用 row(35) 或修正腿长来计算附加反馈。
assert(c.longitudinal && c.heading && c.projection && c.allocate && ...
    c.speedScale==.15 && c.relativeDamping==0 && ~c.historical);
n=size(Y,2);
delay=r.hipDelay;
delta=zeros(14,1);
filtered=zeros(4,1);
rates=[4 10 12 14];
queue=zeros(4,n+delay);
a=zeros(10,n);
before(15)=0;
[~,~,~,state]=wbr14_j2_step(before,t.K(:,:,1),c,[],p);
for i=1:n
    row=Y(:,i);
    filtered=filtered+[.6;.6;.01;.30].*(delta(rates)-filtered);
    row(1:14)=row(1:14)+delta;
    row(rates)=Y(rates,i)+filtered;
    row(34)=row(34)+delta(1);
    % 主动清空历史位置目标，重复结果应与共享入口一致。
    row(15)=0;
    [~,u,hip,state,d]=wbr14_j2_step(row,t.K(:,:,i),c,state,p);
    du=u-t.u(:,i);
    queue(:,i+delay)=du(3:6);
    du(3:6)=queue(:,i);
    yaw=row(3)-Y(3,1);
    a(:,i)=[row(34)-Y(34,1);row(2);atan2(sin(yaw),cos(yaw))*180/pi;...
        row([9 11])*180/pi;max(abs(u(1:2)));max(abs(hip));d(1);d(3);d(10)];
    j=ceil(i/20);
    delta=t.A(:,:,j)*delta+t.B(:,:,j)*du;
end
pos=a(1,:);
yaw=a(3,:);
peaks=max(abs(a(4:7,:)),[],2);
measured=[max(pos)-min(pos),sum(abs(diff(pos))),pos(end),max(yaw)-min(yaw),...
    yaw(end),max(abs(a(2,:))),peaks'];
reference=[r.posSpan r.travel r.lastPos r.yawSpan r.lastYaw r.peakV ...
    r.maxPitch r.maxRoll r.wheelNm r.hipNm];
maxDiff=max(abs(measured-reference));
assert(maxDiff<1e-8 && peaks(3)<=p.wheelLimit+1e-8 && peaks(4)<=p.hipLimit+1e-8);
lock=find(a(8,:),1);
lockSpan=NaN;
endError=NaN;
if isempty(lock)
    lock=NaN;
else
    lockSpan=max(pos(lock:end))-min(pos(lock:end));
    endError=a(9,end);
    assert(abs(pos(end)-pos(lock)-endError)<1e-8);
end
result=table(rebound(pos,Y(2,1)),rebound(yaw,Y(4,1)),lock-1,lockSpan,endError,a(2,end),...
    sum(a(6,:)>=p.wheelLimit-1e-8),sum(a(7,:)>=p.hipLimit-1e-8),sum(a(10,:)),maxDiff,...
    'VariableNames',{'posReturn','yawReturn','lockTick','lockSpan','endError','endV',...
    'wheelSat','hipSat','pairLift','maxDiff'});
end

function distance=rebound(signal,initialRate)
% 沿初速度方向的峰值到其后反向极值。初速度为零时不指定方向。
if initialRate==0
    distance=NaN;
    return
end
directed=sign(initialRate)*signal;
[peak,k]=max(directed);
distance=peak-min(directed(k:end));
end
