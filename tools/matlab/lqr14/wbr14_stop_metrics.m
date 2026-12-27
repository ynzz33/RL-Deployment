function [r,tr] = wbr14_stop_metrics(p,b,t,opt,label,order)
% 起点为请求零速的第一拍。评估全部使用实体状态，含噪传感器不充当验证真值。
if nargin<6, order=2; end
[raw,tr]=wbr14_sim(p,b,t,"StockQR",order,opt);
dt=p.dt;
x=tr.state; v=x(2,:); s=x(1,:)-x(1,1);
r=struct('label',string(label),'height',t.command(1),'request',t.request, ...
    'condition',t.condition,'Irest',p.roll,'delay',p.delay,'entryV',v(1),'status',raw.status, ...
    'outside',raw.outsideAngleMs+raw.outsideLengthMs,'preOutside',t.preOutside,'peakM',nan, ...
    'pathM',nan,'forwardM',nan,'returnM',nan,'firstM',nan,'firstS',nan,'settleS',nan, ...
    'driftAfterM',nan,'reverseV',nan,'finalM',nan,'lastRangeMm',nan,'tailSpeed',nan, ...
    'pitchDeg',raw.pitchPeakdeg,'rollDeg',raw.rollPeakdeg,'pitchRMSdeg',raw.pitchRMSdeg, ...
    'rollRMSdeg',raw.rollRMSdeg,'swingRad',max(abs(x([5 7],:)),[],'all'), ...
    'heightRMSmm',raw.heightRMSmm,'hipNm',raw.hipPeakNm,'wheelNm',raw.wheelPeakNm, ...
    'hipSatMs',raw.hipSatMs,'wheelSatMs',raw.wheelSatMs,'captureS',nan,'correction',nan);
measured=x([5 7],:);
if isfield(t,'angleBias'),measured=measured+t.angleBias;end
r.measuredSwing=max(abs(measured),[],'all');
r.measuredOutside=nnz(any(abs(measured)>b.angle(end),1));
r.minLength=raw.minLength;r.maxLength=raw.maxLength;
r.pitchRateDeg=max(abs(x(10,:)))*180/pi;
r.rollRateDeg=max(abs(x(12,:)))*180/pi;
r.floorMs=raw.floorMs;
r.axleM=nan;r.wheelReachM=nan;r.wheelStepNm=nan;
if raw.status~="ok",return;end
% 机身坐标与轮心不是同一个点。同时统计两轮中点与更远的一侧，均扣除松杆时的初值。
centers=s+[-p.b;p.b]*(x(3,:)-x(3,1))+tr.L.*sin(x([5 7],:));
centers=centers-centers(:,1);
r.axleM=max(abs(mean(centers,1)));
r.wheelReachM=max(abs(centers),[],'all');
torque=tr.effective(1:2,:);
if isfield(t,'initial'),torque=[t.initial.last(1:2) torque];end
r.wheelStepNm=max(abs(diff(torque,1,2)),[],'all');
n=numel(s);
tail=n-round(.5/dt)+1:n;
r.peakM=max(abs(s));
r.pathM=sum(abs(diff(s)));
r.finalM=s(end);
r.lastRangeMm=1000*(max(s(tail))-min(s(tail)));
r.tailSpeed=max(abs(v(tail)));
if t.request~=0
    advance=sign(t.request)*s;
    r.forwardM=max(advance);
    r.returnM=r.forwardM-advance(end);
    r.reverseV=max(0,max(-sign(t.request)*v));
end
% 首次连续 200 ms 进入 ±0.05 m/s，以及最后一次超出该范围后的稳定时间。
N=round(.2/dt);
inside=abs(v)<=.05;
idx=find(movsum(inside,[0 N-1])==N,1,'first');
if ~isempty(idx)
    r.firstM=s(idx);r.firstS=(idx-1)*dt;
    r.driftAfterM=max(abs(s(idx:end)-s(idx)));
end
last=find(~inside,1,'last');
if isempty(last),last=0;end
if last<=n-N, r.settleS=last*dt;end
if isfield(tr,'stop')
    capture=find(tr.stop(1,:)==1,1);
    if ~isempty(capture), r.captureS=(capture-1)*dt; end
    r.correction=max(abs(tr.stop(3,:)));
end
end
