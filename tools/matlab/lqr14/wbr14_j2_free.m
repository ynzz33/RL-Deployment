function report=wbr14_j2_free(modes,variants,tag,outputDir)
% 不输入真实后续状态的非线性闭环。低、中、高采用各自真实目标，越表只记统计。
if nargin<1,modes=["Zero","DampedHold","HoldAlloc","HoldCapture"];end
if nargin<2,variants=0;end
if nargin<3,tag="free";end
if isstruct(modes),configs=modes;modes=[configs.name];else,configs=arrayfun(@wbr14_j2_options,modes);end
[p,bank,folder,X,starts,keys]=wbr14_j2_data();
events=readtable(fullfile(folder,'..','20261227_5800H_LQR14_联合低权重','实车反馈与驻车复核','paired-parking.csv'),'TextType','string');
if nargin>=4
    folder=outputDir;
    if ~isfolder(folder),mkdir(folder);end
end
tasks={};
for h=[.14 .235 .33]
    for key=["rise","stop","turn","reverse"]
        t=wbr14_stop_test(p,h,0,5,0);t.name=key;
        t.release=1;
        if key=="rise"
            t=initial(t,X(:,1),0,p);
            t.legRef=ramp(X(29:30,1),h,numel(t.time),p.dt);
            t.height=reshape(mean(t.legRef,2),2,[]);
        else
            go=t.time>=.8 & t.time<2.6;
            t.speed(go)=1;
            if key=="turn"
                t.yaw(t.time>=1.25 & t.time<2.6)=1;
            elseif key=="reverse"
                t.speed(t.time>=1.7 & go)=-1;
            end
            t.release=find(t.time>=2.6,1);
        end
        tasks{end+1}=t; %#ok<AGROW>
    end
end
for name=["E09","E05","C07","P17","P13","P16"]
    ev=events(events.id==name,:);
    ix=starts(keys==extractBefore(name,2))+ev.startIndex;
    first=X(:,ix);before=X(:,ix-1);
    t=wbr14_stop_test(p,ev.level_mm/1000,0,max(4,ev.ticks*p.dt),0);
    t.name=name;t=initial(t,first,before(16),p);
    t.before=before;
    t.release=1;
    tasks{end+1}=t; %#ok<AGROW>
end
allrows=cell(numel(tasks)*numel(modes)*numel(variants),1);j=0;
for variant=variants
    a=p;
    if variant~=0
        a.roll=.45+.30*sign(variant);a.delay=1;
        a.gravityScale=1+.05*sign(variant);a.springScale=1-.05*sign(variant);
    end
    for i=1:numel(tasks)
        t=tasks{i};t.hipLag=double(variant~=0)*6;
        for im=1:numel(modes)
            t.j2=configs(im);mode=t.j2.name;
            [s,tr]=wbr14_sim(a,bank,t,"Joint14",2);
            k=find(isfinite(tr.state(1,:)),1,'last');
            start=min(k,t.release);q=start:k;
            od=tr.state(1,q)-tr.state(1,start);yaw=tr.state(3,q)-tr.state(3,start);
            v=tr.state(2,q);tail=max(start,k-499):k;
            first=find(tr.j2(1,q)>0,1);if isempty(first),first=nan;end
            name=t.name;h=t.command(end);j=j+1;
            allrows{j}=table(mode,name,h,variant,s.status,s.seconds,max(od)-min(od),sum(abs(diff(od))),od(end), ...
                max(abs(od)),max([0 abs(diff(od))]),max(yaw)*180/pi-min(yaw)*180/pi,yaw(end)*180/pi,...
                s.rollPeakdeg,s.pitchPeakdeg,max(abs(tr.state(9,tail)))*180/pi,max(abs(tr.state(11,tail)))*180/pi, ...
                max(abs(v)),max(abs(tr.state(2,tail))),s.hipPeakNm,s.wheelPeakNm,s.hipSatMs,s.wheelSatMs,s.floorMs, ...
                s.outsideLengthMs,s.outsideAngleMs,s.minLength,s.maxLength,first-1, ...
                'VariableNames',{'mode','scenario','height','stress','status','seconds','spanM','travelM','endM','maxM','maxStepM','yawSpanDeg',...
                'yawEndDeg','peakRoll','peakPitch','tailPitch','tailRoll','peakV','tailV','peakHip','peakWheel','hipSatMs','wheelSatMs','floorMs',...
                'outsideLengthMs','outsideAngleMs','minLeg','maxLeg','lockMs'});
        end
    end
    fprintf('free study completed disturbance %g\n',variant);
end
report=vertcat(allrows{:});writetable(report,fullfile(folder,tag+".csv"));
for mode=modes
    rows=report(report.mode==mode,:);
    fprintf('%s: completed %d/%d peak pitch after 0.5 s tail %.3f roll %.3f hip %.2f, worst residual speed %.3f\n',...
        mode,nnz(rows.status=="ok"),height(rows),max(rows.tailPitch),max(rows.tailRoll),max(rows.peakHip),max(rows.tailV));
end
disp(report(report.status~="ok",{'mode','scenario','height','stress','seconds'}));
end
function t=initial(t,row,previous,p)
x=row(1:14);x(1)=0;t.x=x;
locked=row(15)~=0;
t.initial=struct('x',x,'filt',x([4,10,12,14]),'pos',row(1)-p.dt*x(2)*locked,'armed',locked,...
    'previous',previous,'yaw',row(17),'last',row(49:54),'limit',row(33),'drive',0,'plan',0);
end
function ref=ramp(initial,h,n,dt)
ref=zeros(2,2,n);ref(1,:,1)=initial';
for k=2:n
    prev=ref(1,:,k-1);old=ref(2,:,k-1);gap=h-prev;
    goal=sign(gap).*min(1.3,sqrt(2*abs(gap)+.25*dt^2)-.5*dt);
    v=min(old+dt,max(old-dt,goal));
    hit=abs(gap)<=dt^2 & abs(gap/dt-old)<=dt;
    v(hit)=gap(hit)/dt;
    ref(:,:,k)=[prev+v*dt;v];
end
end
