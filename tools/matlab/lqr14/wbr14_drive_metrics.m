function [row,tr] = wbr14_drive_metrics(p,bank,test,method,option)
% 速度平台上最后 0.5 s 的均速、同向超调和松杆后的最大位移。
[row,tr]=wbr14_sim(p,bank,test,method,2,option);
i=find(test.speed~=0);
assert(max(test.speed(i))==min(test.speed(i)));
g=test.speed(i(1)); half=round(.5/p.dt);
v=tr.state(2,i)*sign(g);
row.level=test.x(13); row.goal=g;
row.endV=mean(v(end-half+1:end))*sign(g);
row.absBias=abs(row.endV-g);
row.over=max(0,max(v)-abs(g));
row.sustainedRMS=sqrt(mean((v-abs(g)).^2));
row.peakBeforeRelease=max(v);
row.departure=abs(tr.state(1,i(end))-tr.state(1,i(1))-p.dt*numel(i)*g);
row.lastV=max(abs(tr.state(2,end-half+1:end)));
row.tailHeight=mean(tr.error(13,i(end-half+1:end)))*1000;
row.stepWheel=max(abs(diff(tr.effective(1:2,:),1,2)),[],'all');
end
