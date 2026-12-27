function report=wbr14_verify_joint(tag)
% 固定完整联合增益，比较真实交接初态、标准扰动和冻结小扰动。测试不改 K 或生成执行命令。
p=wbr14_config();
folder=fullfile(p.out,'joint',tag);
if ~isfolder(folder),mkdir(folder);end
r=load(fullfile(p.out,'joint',[tag '.mat']),'p','c','bank','s');
r.p.out=p.out;assert(isequaln(r.p,p));
d=load(fullfile(p.out,'stop','candidate.mat'),'p','bank','option');
d.p.out=p.out;assert(isequaln(d.p,p));
verify_all_nodes(r,p);
logs=fullfile(p.out,'..','..','..','日志与交接包_jetson');
A=readtable(fullfile(logs,'20261226_5800H_LQR14_R3_三档实车','normal-318.csv'),'VariableNamingRule','preserve');
B=readtable(fullfile(logs,'20261226_5800H_LQR14_R3_实车旁路','ride1-complete.csv'),'VariableNamingRule','preserve');
assert(height(A)==318 && height(B)==37968 && all(A.active14==1));
rows={};
for k=1:2
    if k==1, first=A(1,:);else,first=B(1,:);end
    for h=[.235 .14 .33]
        t=entry(p,first,h,"entry"+k);
        rows=[rows;compare(p,t,r,d,true)]; %#ok<AGROW>
    end
end
handoff=vertcat(rows{:});
writetable(handoff,fullfile(folder,'handoff.csv'));
disp(handoff(:,{'method','test','target','status','peakRoll','peakHip','peakF','endPitch','endV'}));
conditions=wbr14_cases(p);
for i=1:numel(conditions)
    rows=[rows;compare(p,conditions(i),r,d,false)]; %#ok<AGROW>
end
% 重用原误差边界，用两端对象和一拍延迟检验起身，原参数不变。
for edge=[-1 1]
    a=p;a.delay=1;a.roll=.45+.30*edge;
    a.springScale=1+.05*edge;a.gravityScale=1-.05*edge;
    for h=[.14 .235 .33]
        t=entry(a,A(1,:),h,"edge"+edge);
        rows=[rows;compare(a,t,r,d,false)]; %#ok<AGROW>
    end
end
report=vertcat(rows{:});
writetable(report,fullfile(folder,'closed_loop.csv'));
disp(report(report.status~="ok",{'method','test','target','status','seconds'}));
for name=["Stock10","Joint14"]
    take=report(report.method==name,:);
    fprintf('%s completed %d/%d, max final |roll| %.4f deg, max final |pitch| %.4f deg, motor hip peak %.4f Nm\n', ...
        name,nnz(take.status=="ok"),height(take),max(take.endRoll),max(take.endPitch),max(take.peakHip));
end
% 现有 margin.m 的固定点和惯量范围，不对参数作筛选。
k=(1:72)'; mid=.169+.119*mod(k*sqrt(2),1);dl=.013*sin(k*sqrt(5));
points=[mid+dl mid-dl .29*sin(k*sqrt(3)) .27*cos(k*sqrt(7));p.grid p.grid zeros(17,2)];
rho=zeros(10*size(points,1),8);n=0;
for i=1:size(points,1)
    L=points(i,1:2)';theta=points(i,3:4)';
    [x,u]=wbr14_point(L,theta,p);
    K0=wbr14_legacy(L,p);K=wbr14_lookup(r.bank,L,theta,1);
    for I=p.sweep
        a=p;a.roll=I;m=wbr14_linear(x,u,a);
        for delay=0:1
            n=n+1;
            rho(n,:)=[points(i,:) I delay max(abs(eig(wbr14_loop(m,K0,delay)))) max(abs(eig(wbr14_loop(m,K,delay))))];
        end
    end
end
assert(all(isfinite(rho),'all'));
writetable(array2table(rho,'VariableNames',{'L','R','thetaL','thetaR','I','delay','stock','joint'}),fullfile(folder,'poles.csv'));
fprintf('Frozen checks %d, max rho %.9f %.9f, rho>=1: stock %d, joint %d\n',n,max(rho(:,7)),max(rho(:,8)),nnz(rho(:,7)>=1),nnz(rho(:,8)>=1));
end

function t=entry(p,a,h,name)
% 仅首拍取实车值。滤波速度作为初始速度的估计。保持 IMU 横滚，模型按双支撑重新求腿长。
t=wbr14_stop_test(p,h,0,4,0);t.name=name;
x=[0 a.v a.yaw a.yaw_rate a.theta_l a.omega_l a.theta_r a.omega_r ...
    a.pitch a.pitch_rate a.roll a.roll_rate a.height a.height_rate]';
t.x=x;
t.initial=struct('x',x,'filt',x([4,10,12,14]),'pos',0,'armed',false,'previous',0,'yaw',x(3), ...
    'last',[0;0;0;0;110;110],'limit',inf,'drive',0,'plan',0);
dt=p.dt;
t.legRef=zeros(2,2,numel(t.time));
t.legRef(:,:,1)=[a.ref_l a.ref_r;a.ref_rate_l a.ref_rate_r];
for j=2:numel(t.time)
    before=t.legRef(2,:,j-1);
    last=t.legRef(1,:,j-1);
    err=h-last;
    target=sign(err).*min(1.3,sqrt(2*abs(err)+.25*dt^2)-.5*dt);
    rate=min(before+dt,max(before-dt,target));
    stop=abs(err)<=dt^2 & abs(err/dt-before)<=dt;
    rate(stop)=err(stop)/dt;
    t.legRef(:,:,j)=[last+dt*rate;rate];
end
t.height=reshape(mean(t.legRef,2),2,[]);
end

function rows=compare(p,t,r,d,includeR3)
rows=cell(2+includeR3,1);
names=["Stock10","Joint14","R3"];
for i=1:numel(rows)
    if i==3
        [q,a]=wbr14_sim(p,d.bank,t,"StockQR",2,d.option);
    else
        [q,a]=wbr14_sim(p,r.bank,t,names(i),2);
    end
    id=find(isfinite(a.state(1,:))); last=id(max(1,end-199):end);
    F=a.req(5:6,id);F=F+max(0,-10-min(F,[],1));
    H=a.hip(:,id);
    rows{i}=table(names(i),t.name,t.command(end),q.status,q.seconds,p.roll,p.delay,q.rollPeakdeg,...
        max(abs(H),[],'all'),max(abs(F),[],'all'),nnz(any(abs(H)>=40,1)),q.floorMs,q.wheelSatMs, ...
        max(abs(a.state(9,last)))*180/pi,max(abs(a.state(11,last)))*180/pi,max(abs(a.state(2,last))), ...
        q.outsideLengthMs,q.outsideAngleMs, ...
        'VariableNames',{'method','test','target','status','seconds','Irest','delay','peakRoll','peakHip','peakF', ...
        'hipSatMs','floorMs','wheelSatMs','endPitch','endRoll','endV','lengthOutside','angleOutside'});
end
end

function verify_all_nodes(r,p)
% 对每个工作点直接重算 DLQR，含镜像生成的节点，核实整张 K 没有拼块或后处理。
bank=r.bank;delta=0;ct=0;
for k=1:prod(bank.n)
    [a,b,c,d]=ind2sub(bank.n,k);
    [x,u]=wbr14_point([bank.length(a);bank.length(b)],[bank.angle(c);bank.angle(d)],p);
    m=wbr14_linear(x,u,p);
    exact=dlqr(m.Ad,m.Bd,r.c.Q,r.c.R);
    saved=reshape(bank.K(:,k),6,14);
    delta=max(delta,norm(exact-saved,'fro')/max(1,norm(exact,'fro')));
    ct=ct+(norm(saved(1:4,11:14),'fro')>1e-6 && norm(saved(5:6,1:10),'fro')>1e-6);
end
fprintf('Full DLQR consistency %d nodes, maximum relative error %.3g, both cross blocks nonzero at %d nodes\n',prod(bank.n),delta,ct);
assert(delta<1e-7 && ct>0);
end
