function result=wbr14_j2_projection_test()
% 只读 J1 增益和固定测量，所有 CSV 均写到阶段 03。无控制入口和设备依赖。
[p,bank,folder,X,starts,keys]=wbr14_j2_data();
out=fullfile(folder,'03_分配');
if ~isfolder(out),mkdir(out);end
assert(p.hipLimit==40 && size(X,2)==99250);
synthetic(p,X,out);
continuity(p,out);
ev=readtable(fullfile(folder,'..','20261227_5800H_LQR14_联合低权重',...
    '实车反馈与驻车复核','paired-parking.csv'),'TextType','string');
% 上一阶段的 O 组不在本次 5 组输入中。
ev=ev(ismember(extractBefore(ev.id,2),keys),:);
n=size(X,2);
tag=repmat("command",1,n);
event=tag;
idx=zeros(1,n);
group=tag;
for j=1:numel(keys)
    q=starts(j):starts(j+1)-1;
    group(q)=keys(j);
    idx(q)=0:numel(q)-1;
end
for i=1:height(ev)
    j=find(keys==extractBefore(ev.id(i),2));
    q=starts(j)+(ev.startIndex(i):ev.endIndex(i));
    assert(q(end)<starts(j+1) && all(tag(q)=="command") && all(X([16 18],q)==0,'all'));
    tag(q)=ev.kind(i);
    event(q)=ev.id(i);
end
assert(isequal(tag=="command",any(X([16 18],:)~=0,1)));
result=table();
for mode=["Alloc","HoldAlloc"]
    % 两种均由共享 step 计算原始请求，包含统一的偏航预算，相对位置目标为零。
    c=wbr14_j2_options(mode);
    assert(~c.historical && c.allocate && (~isfield(c,'projection') || ~c.projection));
    U=zeros(6,n);A=U;B=U;H=zeros(4,n);D=false(4,n);
    for j=1:numel(keys)
        s=[];
        for k=starts(j):starts(j+1)-1
            row=X(:,k);
            K=wbr14_lookup(bank,row(29:30),row([5 7]),1);
            [u,a,h,s,d]=wbr14_j2_step(row,K,c,s,p);
            [b,g,f]=wbr14_j2_projection(u,reshape(row(36:47),4,3),p,true);
            assert(isequal(d(8:11),double(f)) && isequal(h,g));
            U(:,k)=u;A(:,k)=a;B(:,k)=b;H(:,k)=h;D(:,k)=f;
        end
    end
    sat=D(1,:);
    assert(~any(D(2:4,:),'all') && isequal(A(:,~sat),U(:,~sat)) && isequal(B(:,~sat),U(:,~sat)));
    assert(isequal(A(3:6,:),B(3:6,:)) && max(abs(H),[],'all')<=p.hipLimit);
    assert(isequal(sat,max(abs(U(1:2,:)),[],1)>p.wheelLimit));
    U=U(1:2,:);A=A(1:2,:);B=B(1:2,:);
    C=max(-p.wheelLimit,min(p.wheelLimit,U));
    wheelCheck(U,A,B,p);
    inc=abs(common(B)-common(A));
    opp=common(U).*X(2,:)<0;
    mask={true(1,n),sat,sat & tag=="drive",sat & tag=="drive" & opp,...
        sat & tag=="turn",sat & tag=="command",sat & event=="B07",sat & event=="C05"};
    names=["all","sat","releaseDrive","releaseDriveOpposing","releaseTurn","command","B07","C05"];
    for i=1:numel(mask)
        m=mask{i};
        result=[result;wheelRow(mode,names(i),U(:,m),A(:,m),B(:,m),C(:,m))]; %#ok<AGROW>
    end
    frame=table(group',idx',event',tag',X(2,:)',U(1,:)',U(2,:)',A(1,:)',A(2,:)',B(1,:)',B(2,:)',...
        inc',abs(differential(U)-differential(A))',abs(differential(U)-differential(B))',...
        'VariableNames',{'group','index0','event','kind','v','rawL','rawR','baseL','baseR',...
        'candidateL','candidateR','commonCost','baseDiffLoss','candidateDiffLoss'});
    writetable(frame(sat,:),fullfile(out,mode+"-conflicts.csv"));
    fprintf('%s hip peak %.9f Nm, wheel conflicts %d, no hip/floor conflicts\n',mode,max(abs(H),[],'all'),nnz(sat));
end
writetable(result,fullfile(out,'replay.csv'));
disp(result);
end

function y=common(u)
y=(u(1,:)+u(2,:))/2;
end

function y=differential(u)
y=(u(1,:)-u(2,:))/2;
end

function t=wheelRow(mode,section,u,a,b,c)
% 均按每拍左右平均值、半差计。损失用绝对值，避免正负方向抵消。
ca=abs(common(a)-common(u));cb=abs(common(b)-common(u));cc=abs(common(c)-common(u));
da=abs(differential(a)-differential(u));db=abs(differential(b)-differential(u));
dc=abs(differential(c)-differential(u));
t=table(mode,section,size(u,2),nnz(any(a.*u<0,1)),nnz(any(b.*u<0,1)),...
    nnz(any(abs(a-b)>1e-10,1)),mean(ca),mean(cb),mean(cc),mean(da),mean(db),mean(dc),...
    max([0 cb-ca]),nnz(differential(a)==0 & differential(u)~=0),...
    nnz(differential(b)==0 & differential(u)~=0),...
    'VariableNames',{'mode','section','ticks','baseReversals','candidateReversals','changed',...
    'baseCommonMAE','candidateCommonMAE','clipCommonMAE','baseDiffMAE','candidateDiffMAE',...
    'clipDiffMAE','maxCommonCost','baseDiffZero','candidateDiffZero'});
end

function wheelCheck(u,a,b,p)
% 共模加回差模时原方案可越界 1 ULP，独立报告实际越界数。候选要求严格在界内。
assert(all(abs(a)<=p.wheelLimit+eps(p.wheelLimit),'all') && all(abs(b)<=p.wheelLimit,'all'));
assert(all(b.*u>=0,'all') && all(b(u==0)==0));
% 候选在独立裁剪与共模优先两端之间，正反向均不放大共模或差模。
c=max(-p.wheelLimit,min(p.wheelLimit,u));
assert(all(abs(common(c))<=abs(common(b))+1e-12 & abs(common(b))<=abs(common(a))+1e-12));
assert(all(abs(differential(a))<=abs(differential(b))+1e-12 & ...
    abs(differential(b))<=abs(differential(c))+1e-12));
assert(all(common(u).*common(b)>=-1e-12 & differential(u).*differential(b)>=-1e-12));
end

function synthetic(p,X,out)
% 固定种子取实测映射，扩大请求范围覆盖单腿下界、TB 和关节共同饱和。
seed=20261227;
stream=RandStream('mt19937ar','Seed',seed);
n=6000;
U=([2*p.wheelLimit;2*p.wheelLimit;80;80;350;350].*(2*rand(stream,6,n)-1))+[0;0;0;0;180;180];
h=randi(stream,size(X,2),1,n);
U(:,1:500)=.1*U(:,1:500)+[0;0;0;0;80;80];
A=U;B=U;flags=false(4,n,2);err=zeros(2,n);peak=zeros(2,n);
for i=1:n
    u=U(:,i);
    map=reshape(X(36:47,h(i)),4,3);
    [a,ta,fa]=wbr14_j2_allocate(u,map,p,true);
    [b,tb,fb]=wbr14_j2_projection(u,map,p,true);
    % 单独替换轮矩时先沿用原共模抬升，验证髋和轴力不受影响。
    lifted=u;
    lifted(5:6)=u(5:6)+max(0,-10-min(u(5:6)));
    [w,tw,fw]=wbr14_j2_projection(lifted,map,p,true);
    fw(3)=min(u(5:6))<-10;
    assert(isequal(w,[b(1:2);a(3:6)]) && isequal(tw,ta) && isequal(fw,fa));
    [disabled,td,fd]=wbr14_j2_projection(u,map,p,false);
    [ref,tr,fr]=wbr14_j2_allocate(u,map,p,false);
    assert(isequal(disabled,ref) && isequal(td,tr) && isequal(fd,fr));
    if ~any(fa)
        assert(isequal(a,u) && isequal(b,u) && isequal(ta,tb));
    end
    if min(u(5:6))>=-10
        assert(isequal(a(3:6),b(3:6)) && isequal(ta,tb) && isequal(fa,fb));
    end
    % 交换左右腿。反号试验同时反转轴力映射与补偿的力矩坐标，轴力仍属单向下界。
    for k=1:2
        if k==1
            fn=@wbr14_j2_allocate;z=a;t=ta;f=fa;
        else
            fn=@wbr14_j2_projection;z=b;t=tb;f=fb;
        end
        ri=[2 1 4 3 6 5];rm=[3 4 1 2];
        [r,v,y]=fn(u(ri),map(rm,:),p,true);
        assert(isequal(z(ri),r) && isequal(t(rm),v) && isequal(f,y));
        inv=[-1;-1;-1;-1;1;1];
        [r,v,y]=fn(u.*inv,map.*[-1 1 -1],p,true);
        assert(max(abs(r-z.*inv))<1e-8 && max(abs(v+t))<1e-8 && isequal(f,y));
        err(k,i)=geometryCheck(u,map,p,z,t,f,k==1);
        peak(k,i)=max(abs(t));
        flags(:,i,k)=f;
    end
    A(:,i)=a;B(:,i)=b;
end
wheelCheck(U(1:2,:),A(1:2,:),B(1:2,:),p);
m=flags(3,:,1);
assert(nnz(~any(flags(:,:,1),1))>=500 && any(m) && all(any(flags(4,:,:),2),'all'));
assert(all(B(5:6,:)<=A(5:6,:)+1e-9,'all'));
summary=table();
for k=1:2
    if k==1,z=A;name="base";else,z=B;name="candidate";end
    dF=z(5:6,m)-U(5:6,m);
    excess=max(abs(z(1:2,:)),[],1)-p.wheelLimit;
    row=table(name,seed,n,nnz(~any(flags(:,:,k),1)),nnz(m),nnz(flags(4,:,k)),max(peak(k,:)),max(err(k,:)),...
        nnz(excess>0),max([0 excess]),...
        mean(abs(common(dF))),mean(abs(differential(dF))),max(common(dF)),...
        'VariableNames',{'scheme','seed','samples','feasible','floor','hipProjected','hipPeakNm',...
        'maxOracleError','wheelOverCount','wheelOverMaxNm','floorCommonMAE_N','floorDiffMAE_N','floorMaxLift_N'});
    summary=[summary;row]; %#ok<AGROW>
end
disp(summary);
writetable(summary,fullfile(out,'geometry.csv'));
writetable(wheelRow("random","sat",U(1:2,flags(1,:,1)),A(1:2,flags(1,:,1)),...
    B(1:2,flags(1,:,1)),max(-p.wheelLimit,min(p.wheelLimit,U(1:2,flags(1,:,1))))),fullfile(out,'random-wheel.csv'));
end

function err=geometryCheck(u,map,p,z,t,f,liftBoth)
% 用全部边界直线及目标等值线的交点独立复核，和原求解器消元顺序无关。
T=p.hipLimit;
assert(all(isfinite([z;t])) && all(abs(z(3:4))<=T));
assert(all(abs(z(1:2))<=p.wheelLimit+liftBoth*eps(p.wheelLimit)));
assert(all(z(5:6)>=-10) && all(abs(t)<=T));
F=max(-10,u(5:6));
if liftBoth,F=u(5:6)+max(0,-10-min(u(5:6)));end
v=map(:,1).*F([1 1 2 2])-map(:,2).*max(-T,min(T,u([3 3 4 4])))+map(:,3);
assert(isequal(f,[any(abs(u(1:2))>p.wheelLimit);any(abs(v)>T)||any(abs(u(3:4))>T);...
    min(u(5:6))<-10;any(abs(v)>T)]));
err=0;
for j=1:2
    ix=2*j-1:2*j;
    H=[map(ix,1),-map(ix,2)];bias=map(ix,3);
    q=z([4+j 2+j]);
    assert(max(abs(H*q+bias-t(ix)))<1e-9);
    R=[H;-H;-1 0;0 1;0 -1];d=[T-bias;T+bias;10;T;T];
    goal=[F(j);u(2+j)];
    if all(R*goal<=d)
        optimum=goal;
    else
        optimum=vertices(R,d,goal);
    end
    err=max(err,max(abs(optimum-q)));
end
assert(err<1e-7);
end

function best=vertices(R,d,goal)
persistent pairs
if isempty(pairs),pairs=nchoosek(1:9,2);end
P=[R;eye(2)];b=[d;goal];
i=pairs(:,1);j=pairs(:,2);
det=P(i,1).*P(j,2)-P(i,2).*P(j,1);
ix=det~=0;
i=i(ix);j=j(ix);
v=[(b(i).*P(j,2)-b(j).*P(i,2))./det(ix),...
    (P(i,1).*b(j)-P(j,1).*b(i))./det(ix)]';
v=v(:,all(R*v<=d+1e-9,1));
assert(~isempty(v));
e=abs(v(1,:)-goal(1));
v=v(:,e<=min(e)+1e-9);
[~,k]=min(abs(v(2,:)-goal(2)));
best=v(:,k);
end

function continuity(p,out)
% 合成 VMC，F=240、TB=20 时后髋恰好 40，F=320 时可行区收缩至 TB=0。
M=repmat([-.125 -.5 0;.125 -.5 0],2,1);
W=p.wheelLimit;
cases=[1 .3 0 0 80 80;1.5 0 0 0 80 80;1.5 2/3 0 0 80 80;...
    1.5 1.5 0 0 80 80;1.5 -1.5 0 0 80 80;1.5 .5 0 0 80 80;...
    0 0 40 0 80 80;0 0 20 0 240 80;0 0 20 0 320 80;...
    0 0 20 0 -10 80;0 0 0 0 -20 -20;0 0 0 0 -20 310]';
cases(1:2,:)=cases(1:2,:)*W;
col=[1 2 2 1 1 2 3 5 5 5 5 5];
labels=["wheel","weakZero","weakLimit","tieSame","tieOpposite","commonLimit",...
    "TB","hip","forceVertex","floor","floorTie","floorAndHip"];
report=table();
for k=1:2
    if k==1,fn=@wbr14_j2_allocate;name="base";else,fn=@wbr14_j2_projection;name="candidate";end
    for j=1:numel(col)
        u=cases(:,j);
        [z,t]=fn(u,M,p,true);
        delta=zeros(1,2);
        for i=1:2
            e=zeros(6,1);e(col(j))=10^(-3*i-1);
            for signStep=[-1 1]
                [a,b]=fn(u+signStep*e,M,p,true);
                delta(i)=max(delta(i),max(abs([a-z;b-t])));
            end
        end
        assert(delta(1)<4e-4 && delta(2)<4e-7 && delta(2)<=.0011*delta(1)+1e-12);
        report=[report;table(name,labels(j),delta(1),delta(2),...
            'VariableNames',{'scheme','boundary','step1e_4','step1e_7'})]; %#ok<AGROW>
    end
    % 零系数、秩一以及长腿解析几何，不假设雅可比可逆。
    L=[.34;.36];x=zeros(14,1);x(13)=.34;
    row=wbr14_j2_model_input(x,x,x,L,[100;100],1,0,p);
    maps=cat(3,repmat([.125 0 0;0 -1 2],2,1),repmat([0 -.5 30;0 -.5 10],2,1),...
        repmat([.125 -.5 0;.125 -.5 0],2,1),reshape(row(36:47),4,3));
    for j=1:size(maps,3)
        u=[0;0;70;-60;470;500];map=maps(:,:,j);
        [z,t,f]=fn(u,map,p,true);
        geometryCheck(u,map,p,z,t,f,k==1);
        assert(f(4));
    end
    % 无解特例仅核对继承的离线断言。零映射且补偿超界，任何 F 与 TB 均不可行。
    caught=false;
    try
        fn(zeros(6,1),repmat([0 0 p.hipLimit+1],4,1),p,true);
    catch failure
        if ~contains(failure.message,'本拍不存在'),rethrow(failure);end
        caught=true;
    end
    assert(caught);
    % 使请求和反向请求跨过同一制动饱和边界。轴力不随行驶方向反号。
    U=[W*[-1.5 -1.5 -1.5 -1.5 -1.5;1/4 0 -1/4 -1 -1.5];...
        zeros(2,5);-30 80 80 80 80;100 80 80 80 80];
    Z=U;
    for j=1:size(U,2)
        z=fn(U(:,j),M,p,true);
        reverse=fn(U(:,j).*[-1;-1;1;1;1;1],M,p,true);
        assert(isequal(reverse,z.*[-1;-1;1;1;1;1]));
        Z(:,j)=z;
    end
    if k==1
        assert(norm(Z(1:2,1)/W-[-1;-.25])<1e-12 && isequal(Z(5:6,1),[-10;120]));
    else
        assert(norm(Z(1:2,1)/W-[-1;1/6])<1e-12 && isequal(Z(5:6,1),[-10;100]));
    end
    writetable(array2table([U([1 2 5 6],:);Z([1 2 5 6],:);common(Z);differential(Z)]',...
        'VariableNames',{'TwL','TwR','FL','FR','outL','outR','outFL','outFR','common','halfDiff'}),...
        fullfile(out,name+"-brake.csv"));
end
writetable(report,fullfile(out,'continuity.csv'));
fprintf('PASS 12 boundaries per allocator, 4 special maps each including L=.34/.36 m\n');
end
