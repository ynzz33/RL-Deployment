function [detail,profile]=wbr14_stop_heights(p,b,base,w)
% 冷启动定高网格和往复升降。时间窗 14 s，统计实体、腿长与增益表域。
% 两种方法采用同一初态，高度为参考值；实际髋高由动力学演化，包含稳态偏差。
plain=w;plain.stop.extend=false;
h=[.17:.01:.30 .185]; methods=["R2" "R3" "Clamp"];opts={base,w,plain};
rows=cell(numel(h),numel(opts));profile=struct;
for i=1:numel(h)
    [t,a]=wbr14_stop_fixture(p,b,base,h(i),0,14,0);
    t.name="cold";
    if i==numel(h)
        t.name="heightCycle";
        for j=1:4
            start=[1 4 7 10]; duration=[1.2 1.6 1.5 1.1];
            u=(t.time-start(j))/duration(j);
            d=(-1)^(j+1)*.10;
            t.height(1,:)=t.height(1,:)+.5*d*(1-cos(pi*max(0,min(1,u))));
            only=u>0 & u<1;
            t.height(2,only)=.5*pi*d/duration(j)*sin(pi*u(only));
        end
        t.command=t.height(1,:);
    end
    for k=1:numel(opts)
        [r,tr]=wbr14_stop_metrics(a,b,t,opts{k},methods(k));
        r.caseId=i;r.test=t.name;
        r.actualH=mean(tr.state(13,end-499:end));
        r.minActualH=min(tr.state(13,:));
        r.maxActualH=max(tr.state(13,:));
        rows{i,k}=r;
        if t.name=="heightCycle"
            profile.(methods(k))=struct('time',tr.time,'x',tr.state,'command',t.command);
        end
    end
    if mod(i,5)==0, fprintf('Parking height %d/%d\n',i,numel(h));end
end
detail=struct2table(vertcat(rows{:}));
end
