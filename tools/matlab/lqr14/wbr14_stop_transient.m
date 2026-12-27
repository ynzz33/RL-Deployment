function [summary,tests] = wbr14_stop_transient(p,b,base,w)
% 含转向/升降/姿态扰动的松杆与再投入，验证非零段不会遗留驻车控制权。
rows=cell(8,2);tests=struct;
for i=1:8
    a=p; H=.237; v=1.40;
    if i==3||i==4, v=-1.15; end
    [t,k,a0]=wbr14_stop_test(p,H,v,5.4,0);
    if i==1 || i==2
        % 分别在中等转弯和较大偏航率下，同时松开前进和转向。
        t.yaw(k-850:k-1)=.55*(-1)^i*i;
    elseif i==3 || i==4
        h=1-2*(i==4); t0=t.time-t.time(k);
        time=min(.9,max(0,t0+.45));
        t.height=[H+.022*h*(1-cos(pi*time/.9));.022*h*pi/.9*sin(pi*time/.9)];
        t.command=t.height(1,:);
    elseif i==5
        t.load(1,k:k+110)=35;t.load(6,k:k+110)=-4;
    elseif i==6
        t.load(1,k+1800:k+1900)=-30;t.load(6,k+1800:k+1900)=3;
    elseif i==7
        t.speed(k+180:k+980)=-.75;
    else
        t.speed(k+2200:k+3050)=.75;
    end
    if i<=4,a.delay=1;else,a=a0;end
    for side=1:2
        ctrl=base;
        if side==2,ctrl=w;ctrl.stop.start=k;end
        [r,z]=wbr14_sim(a,b,t,"StockQR",2,ctrl);
        if side==1
            baseline=z; name="R2";
        else
            assert(isequaln(z.state(:,1:k),baseline.state(:,1:k)));
            assert(isequaln(z.effective(:,1:k-1),baseline.effective(:,1:k-1)));
            assert(all(isnan(z.stop(1,t.speed~=0))));
            name="R3";
        end
        j=k:numel(t.time);
        if i>6, j=k:find(t.speed~=0,1,'last');end
        r.label=name;r.caseId=i;
        r.entrySpeed=z.state(2,k);
        r.pitchStop=max(abs(z.state(9,j)))*180/pi;
        r.rollStop=max(abs(z.state(11,j)))*180/pi;
        r.peakStop=max(abs(z.state(1,j)-z.state(1,k)));
        r.tailV=max(abs(z.state(2,end-499:end)));
        r.deepestLean=max(abs(z.state([5 7],j)),[],'all');
        rows{i,side}=r;
        if i<=2 || i==4 || i==6
            tests.(sprintf('case%d',i)).(name)=struct('x',z.state(:,j),'time',t.time(j)-t.time(k));
        end
    end
end
summary=vertcat(rows{:});
end
