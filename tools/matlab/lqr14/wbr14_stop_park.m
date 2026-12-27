function [option,screen,ranked] = wbr14_stop_park(p,bank,option)
% 以静置位移峰值、尾端偏差和姿态作为驻车初筛，未读取验证集结果。
% 名义初值来自第二轮高度先验。未知竖向外载和角度误差分别改变。
[kp,ki] = ndgrid([1 1.5 2.2 3],[.35 .75 1.25 2 3]);
levels=[.198 .228 .269]; n=numel(kp);
rows=cell(n,numel(levels)*2);
for j=1:numel(levels)*2
    [t,~,a]=wbr14_stop_test(p,levels(ceil(j/2)),0,5,(-1)^j);
    if j>3,t.load(7,:)=28;end
    t.request=0; t.preOutside=0; t.condition=(-1)^j;
    if j==3 || j==4
        t.x(9)=.018;
        t.x(11)=-.03;
    end
    for i=1:n
        q=option;
        q.stop.gain=kp(i); q.stop.integral=ki(i);
        r=wbr14_stop_metrics(a,bank,t,q,"park");
        r.kp=kp(i);r.ki=ki(i);
        r.loss=r.peakM/.055 + abs(r.finalM)/.018 + r.pathM/.25 + ...
            r.tailSpeed/.025 + r.pitchDeg/1.2 + r.rollRMSdeg/.55;
        if ~isfinite(r.loss) || r.outside>0 || r.wheelSatMs+r.hipSatMs>0, r.loss=inf; end
        rows{i,j}=r;
    end
    fprintf('Park screening %d/%d\n',j,size(rows,2));
end
screen=struct2table(vertcat(rows{:}));
loss=reshape(screen.loss,n,[]);
score=.5*max(loss,[],2)+.5*mean(loss,2);
ranked=table(kp(:),ki(:),score,max(reshape(screen.peakM,n,[]),[],2), ...
    max(abs(reshape(screen.finalM,n,[])),[],2), ...
    'VariableNames',{'kp','ki','score','peak','final'});
ranked=sortrows(ranked,'score');
assert(isfinite(ranked.score(1)));
option.stop.gain=ranked.kp(1);option.stop.integral=ranked.ki(1);
disp(ranked(1:4,:));
end
