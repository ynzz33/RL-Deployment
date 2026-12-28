function report=wbr14_d2_closed(out,stress,historical)
% 1 ms 双轮接地试验。零位移目标、驻车和航向均调用当前 C++。仅切换末端分配。
% 允许在归档目录传入旧执行器函数作对照。控制模型保持 60 mm、名义惯量及标定。
% stress=0 为标称，±1 为组合扰动，2 单独延迟四髋 6 ms，3 单独延迟双轮 1 ms。
if nargin<2,stress=0;end
if nargin<3,historical=[];end
assert(isscalar(stress) && ismember(stress,[-1 0 1 2 3]));
p=wbr14_config();assert(p.r==.060 && p.hipLimit==40);
f=fopen(fullfile(p.out,'joint','joint_0.7_3_0.01_0.4.bin'),'rb');assert(f>=0);
cleanup=onCleanup(@()fclose(f));wbr14_d2_native('init',fread(f,inf,'*uint8'));clear cleanup
modes=["clip","D2"];
if ~isempty(historical),modes=["historic",modes];end
tests=["stop","turn","reverse","pitch","roll","combined","brakeTurn","legRate"];
rows=cell(3*numel(modes)*numel(tests),1);i=0;
for height=[.14 .235 .33]
    for name=tests
        for mode=modes
            i=i+1;
            rows{i}=runCase(height,name,mode,p,stress,historical);
        end
    end
    fprintf('closed-loop %.3f m stress %d complete\n',height,stress);
end
report=vertcat(rows{:});
writetable(report,fullfile(out,"closed-"+string(stress)+".csv"));
for mode=modes
    q=report(report.mode==mode,:);
    fprintf('%s tracks %d/%d, wheel conflicts %d, hip conflicts %d, negative F %d, peak hip %.4g, peak wheel %.4g\n',...
        mode,nnz(q.status=="ok"),size(q,1),sum(q.wheelTicks),sum(q.hipTicks),sum(q.negativeTicks),max(q.peakHip),max(q.peakWheel));
end
end

function row=runCase(H,name,mode,p,stress,historical)
% 滚转扰动改变两侧相容腿长。延迟作用于实际电机力矩，使用当拍几何反算。
plant=p;lag=0;delay=0;
if abs(stress)==1
    plant.roll=p.roll+.30*sign(stress);
    plant.springScale=1-.05*sign(stress);
    plant.gravityScale=1+.05*sign(stress);
    lag=6;delay=1;
elseif stress==2
    lag=6;
elseif stress==3
    delay=1;
end
x=wbr14_trim(H,p);
t=0:p.dt:3.5-p.dt;n=numel(t);vref=zeros(1,n);wref=vref;
start=1;go=t>=.5 & t<1.9;
switch name
    case "stop"
        vref(go)=2;start=find(t>=1.9,1);
    case "turn"
        vref(go)=1.25;wref(t>=.8 & go)=1.6;start=find(t>=1.9,1);
    case "reverse"
        vref(go)=1.5;vref(t>=1.2 & go)=-1.5;start=find(t>=1.9,1);
    case "brakeTurn"
        vref(go)=2.8;vref(t>=1.2 & go)=-2.8;
        wref(t>=.8 & go)=2.5;start=find(t>=1.9,1);
    case "legRate"
        % 独立合成非对称摆速冲击，与测量快照分开统计。
        x([2 5 6 7 8 9 10 11 12])=[-1.3;-.05;-6.35;.006;-.27;-.239;.88;-.122;-.315];
    case "pitch"
        x(9)=.17;x(10)=.8;
    case "roll"
        x(11)=-.19;x(12)=-1.5;
    case "combined"
        x(5)=.11;x(7)=-.09;x(9)=-.14;x(10)=-.8;x(11)=-.15;x(12)=-1.1;
end
wbr14_d2_native('reset');
ii=[4 10 12 14];alpha=[.6;.6;.01;.30];filt=x(ii);
tr=nan(14,n);wheel=zeros(2,n);tau=zeros(4,n);sat=false(3,n);
lens=nan(2,n);budget=inf;status="ok";applied=nan(6,n);
for k=1:n
    theta=x([5 7]);L=(x(13)+[p.b;-p.b]*sin(x(11)))./(cos(x(11))*cos(theta));
    % 与 wbr14_sim 相同的模型适用性标记，只结束离线轨迹，没有控制门槛。
    if any(~isfinite(x)) || max(abs(x([5 7 9 11])))>.60 || ...
            min(L)<=abs(p.upper-p.lower)+1e-4 || max(L)>=p.upper+p.lower-1e-4
        status="left_model";break
    end
    tr(:,k)=x;lens(:,k)=L;
    filt=filt+alpha.*(x(ii)-filt);y=x;y(ii)=filt;
    goal=zeros(14,1);goal(2)=vref(k);goal(4)=wref(k);
    z=min(.31,max(.15,L));goal([5 7])=[.5*z(1)-.1045;.627*z(2)-.1208];
    goal(13)=H*mean(cos(goal([5 7])));
    support=25.544*9.81/2-70+62*min(1,max(0,(goal(13)-.14)/.19));
    turn=.2*25.544*(mean(L)+p.r+p.c)*y(2)*y(4)/.42551;
    budget=min([5,budget+3*p.dt,9.81*.42551*.7/(2*(max([L;H])+p.r+p.c)*max(.05,abs(y(2))))]);
    [~,d]=wbr14_actuation(zeros(6,1),L,theta,p);
    a=[d.j(1);-d.j(1);d.j(2);-d.j(2)];pair=[1 1 2 2];
    map=[a;-.5*ones(4,1);-a.*d.spring(pair);-.5*d.gravity(pair)];
    obs=[y;goal;L;support-turn;support+turn;budget;map];
    if mode=="D2"
        f=wbr14_d2_native('feedback',obs,[p.wheelLimit;p.hipLimit]);
        assert(f(17)==double(any(f(15:16))));
    else
        f=wbr14_d2_native('feedback',obs);
    end
    u=f(1:6);
    wheel(:,k)=f(13:14);
    tau(:,k)=f(7:10);
    sat(1:2,k)=logical(f(15:16));
    if mode=="historic"
        [tau(:,k),sat(2,k)]=historical(u,map,p);
    end
    h=tau(:,max(1,k-lag));w=wheel(:,max(1,k-delay));
    effective=[w;h(1:2:3)+h(2:2:4)+plant.gravityScale*d.gravity;...
        (h(1:2:3)-h(2:2:4))./(2*d.j)+plant.springScale*d.spring];
    sat(3,k)=min(effective(5:6))<0;
    applied(:,k)=effective;
    load=zeros(7,1);load(6)=(p.mb+2*p.ml)*(x(13)+p.c)*x(2)*x(4);
    dx=wbr14_plant(x,effective,plant,load);
    x=x+p.dt*wbr14_plant(x+.5*p.dt*dx,effective,plant,load);
end
q=find(isfinite(tr(1,:)));last=q(end);tail=max(1,last-499):last;
ref=min(start,last);after=ref:last;
assert(all(isfinite(applied(:,q)),'all') && max(abs(wheel),[],'all')<=p.wheelLimit && max(abs(tau),[],'all')<=p.hipLimit);
deg=@(a)max(abs(a))*180/pi;
row=table(name,H,mode,stress,status,last,deg(tr(9,q)),deg(tr(11,q)),deg(tr(9,tail)),deg(tr(11,tail)),...
    max(abs(tr(2,tail))),max(abs(tr(13,q)-H)),max(abs(tr(1,after)-tr(1,ref))),...
    deg(tr(3,after)-tr(3,ref)),nnz(sat(1,:)),nnz(sat(2,:)),nnz(sat(3,:)),...
    min(applied(5:6,q),[],'all'),max(applied(5:6,q),[],'all'),...
    max(abs(tau),[],'all'),max(abs(wheel),[],'all'),min(lens(:,q),[],'all'),max(lens(:,q),[],'all'),...
    'VariableNames',{'name','height','mode','stress','status','ticks','pitchDeg','rollDeg','tailPitch','tailRoll',...
    'tailSpeed','heightError','stopTravel','yawDrift','wheelTicks','hipTicks','negativeTicks','minF','maxF',...
    'peakHip','peakWheel','minLength','maxLength'});
end
