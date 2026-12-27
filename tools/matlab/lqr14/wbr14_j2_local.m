function report=wbr14_j2_local(modes,names,delays,step,outputDir)
% 实测参考轨迹的时变小扰动试验。把同一拍 J1 模型残差作为外部条件固定，
% 仅传播候选相对 J1 的状态差。不能用它证明真实闭环表现。
if nargin<1
    modes=["J1","Zero","Alloc","Origin","Position","Wheel","YawLock","Yaw","YawFixed","Combined","CombinedA",...
        "CombinedW","CombinedFixed","Damp","Anchor","PositionDamped","DampedHold","HoldAlloc","HoldCapture"];
end
if nargin<2,names=["E09","C07","E05","P17","P13","P16","P08","P09"];end
if nargin<3,delays=[0 6];end
if nargin<4,step=20;end
if isstruct(modes),configs=modes;modes=[configs.name];else,configs=arrayfun(@wbr14_j2_options,modes);end
[p,bank,folder,X,starts,keys]=wbr14_j2_data();
ev=readtable(fullfile(folder,'..','20261227_5800H_LQR14_联合低权重','实车反馈与驻车复核','paired-parking.csv'),'TextType','string');
if nargin>=5
    folder=outputDir;
    if ~isfolder(folder),mkdir(folder);end
end
rows=cell(numel(names)*numel(modes)*numel(delays),1);idx=0;
for name=names
    event=ev(ev.id==name,:);
    assert(height(event)==1 && event.startIndex>0);
    a=starts(keys==extractBefore(name,2));
    keep=a+(event.startIndex:event.endIndex);
    assert(max(keep)<starts(find(keys==extractBefore(name,2))+1));
    track=prep(X(:,keep),bank,p,step);
    for delay=delays
        for im=1:numel(modes)
            c=configs(im);mode=c.name;
            [tr,r]=run_case(track,X(:,keep(1)-1),c,p,delay);
            idx=idx+1;
            r.event=name;r.mode=mode;r.hipDelay=delay;
            rows{idx}=r;
            if delay==0 && any(name==["E09","E05","C07","P17"]) && ...
                    any(mode==["J1","Zero","Origin","Position","CombinedA","CombinedW","CombinedFixed","DampedHold","HoldCapture","HoldAlloc","MergedP","PullBrake"])
                writetable(tr(1:10:end,:),fullfile(folder,name+"-"+mode+".csv"));
            end
        end
    end
    fprintf('Completed event %s, %d observations\n',name,numel(keep));
end
report=vertcat(rows{:});writetable(report,fullfile(folder,'local-study.csv'));
disp(report(report.event=="E09" & report.hipDelay==0,{'mode','posSpan','travel','yawSpan','peakV','maxPitch','maxRoll','exit'}));
end

function t=prep(Y,bank,p,step)
n=size(Y,2);
t=struct('Y',Y,'step',step);
t.K=zeros(6,14,n);
t.U=zeros(6,n);
t.Ad=zeros(14,14,ceil(n/step));t.Bd=zeros(14,6,ceil(n/step));t.J=zeros(2,7,ceil(n/step));
t.rel=zeros(1,n);j=0;
for i=1:n
    row=Y(:,i);x=row(1:14);L=row(29:30);
    K=wbr14_lookup(bank,L,x([5 7]),1);
    t.K(:,:,i)=K;
    e=x-row(15:28);e(3)=atan2(sin(e(3)),cos(e(3)));
    ratio=(K(1,3)-K(2,3))/(K(1,4)-K(2,4));
    scale=min(1,row(33)/max(eps,abs(row(18)-ratio*e(3))));
    e(3)=e(3)*scale;e(4)=x(4)-scale*row(18);
    u=-K*e;u(5:6)=u(5:6)+row(31:32);
    assert(max(abs(u-row(49:54)))<1e-4);
    u(1:2)=min(p.wheelLimit,max(-p.wheelLimit,u(1:2)));
    u(3:4)=min(40,max(-40,u(3:4)));
    u(5:6)=u(5:6)+max(0,-10-min(u(5:6)));
    t.U(:,i)=u;
    if mod(i-1,step)==0
        j=j+1;
        m=wbr14_linear(x,u,p);
        t.Ad(:,:,j)=m.Ad;t.Bd(:,:,j)=m.Bd;t.J(:,:,j)=m.G(:,5:6)'; % 轴力两列为腿长雅可比的转置
    end
    t.rel(i)=dot_mean(x,L,t.J(:,:,j),p.r);
end
end

function v=dot_mean(x,L,J,r)
angle=x([5 7]);w=x([6 8]);rate=J*x(2:2:14);
v=.5*sum(rate.*sin(angle)+L.*cos(angle).*w+r*(w+2*x(10)));
end

function [trace,r]=run_case(t,before,c,p,delay)
Y=t.Y;n=size(Y,2);mm=zeros(13,n);delta=zeros(14,1);lp=zeros(4,1);
ii=[4 10 12 14];alpha=[.6;.6;.01;.30];history=zeros(6,n);left=false;
% 案例从松杆前一拍开始，继承当拍驾驶/转向状态，J1 的历史目标来自日志本身。
[~,~,~,s]=wbr14_j2_step(before,t.K(:,:,1),c,[],p);
pos0=Y(34,1);yaw0=Y(3,1);j=0;
for i=1:n
    if mod(i-1,t.step)==0,j=j+1;end
    row=Y(:,i);lp=lp+alpha.*(delta(ii)-lp);meas=delta;meas(ii)=lp;
    if row(15)==0,meas(1)=0;end
    row(1:14)=row(1:14)+meas;
    row(34)=row(34)+delta(1);
    L=row(29:30)+t.J(:,:,j)*delta(1:2:13);
    row(35)=row(35)+delta(2)+dot_mean(row(1:14),L,t.J(:,:,j),p.r)-t.rel(i);
    row(29:30)=L;
    [~,u,hip,s,d]=wbr14_j2_step(row,t.K(:,:,i),c,s,p);
    if d(9) && ~c.allocate
        map=reshape(row(36:47),4,3);
        for side=1:2
            ix=2*side-1:2*side;
            u([4+side 2+side])=[map(ix,1),-map(ix,2)]\(hip(ix)-map(ix,3));
        end
    end
    history(:,i)=u-t.U(:,i);
    du=history(:,i);
    if delay>0
        if i<=delay,du(3:6)=0;else,du(3:6)=history(3:6,i-delay);end
    end
    angle=atan2(sin(row(3)-yaw0),cos(row(3)-yaw0));
    mm(:,i)=[row(61)-Y(61,1);row(34)-pos0;row(2);angle*180/pi;row(9)*180/pi;row(11)*180/pi;...
        max(abs(hip));max(abs(u(1:2)));d(1);d(3);d(5);max(abs(delta([5,7,9,11])));delta(13)];
    delta=t.Ad(:,:,j)*delta+t.Bd(:,:,j)*du;
    % 只报告离开局部线性近似的结果，不把试验界作为控制门槛。
    if any(~isfinite(delta)) || max(abs(delta([5 7 9 11])))>.15 || abs(delta(13))>.05
        left=true;break
    end
end
mm=mm(:,1:i);names={'sec','distance','speed','yaw','pitch','roll','hip','wheel','locked','posErr','yawErr','angleDelta','heightDelta'};
trace=array2table(mm','VariableNames',names);
if c.historical
    assert(~left && max(abs(history),[],'all')<1e-7);
    assert(max(abs(trace.distance-(Y(34,:)'-pos0)))<1e-7);
end
P=trace.distance;
r=table(i,left,max(P)-min(P),sum(abs(diff(P))),P(end),max(trace.yaw)-min(trace.yaw),trace.yaw(end),...
    max(abs(trace.speed)),max(abs(trace.pitch)),max(abs(trace.roll)),max(trace.hip),max(trace.wheel),max(trace.angleDelta),max(abs(trace.heightDelta)),...
    'VariableNames',{'ticks','exit','posSpan','travel','lastPos','yawSpan','lastYaw','peakV','maxPitch','maxRoll','hipNm','wheelNm','angleDelta','heightDelta'});
end
