function report=wbr14_d2_replay(out)
% 当拍对照。输入由归档目录的 prepare_d2.py 验证，含全部触限拍与相邻拍。
% 有效力用同拍映射反算。加速度误差为模型中的 (M\G)*(u分配-u请求)，不外推实车轨迹。
p=wbr14_config();W=p.wheelLimit;T=p.hipLimit;
assert(p.r==.060 && T==40);
f=fopen(fullfile(out,'frames.dat'),'rb','ieee-le');assert(f>=0);
cleanup=onCleanup(@()fclose(f));
X=fread(f,[55 inf],'double');clear cleanup
n=size(X,2);assert(n==13330 && all(isfinite(X),'all'));
map=X(17:32,:);u=X(33:38,:);
i0=X(53,:);group=X(55,:);valid=X(54,:)>0;
assert(nnz(~valid)==19 && nnz(X(48,:))==2199);
B=zeros(7,6,n);Bg=B;mismatch=zeros(1,n);
for k=1:n
    [~,model]=wbr14_plant(X(1:14,k),u(:,k),p);
    [~,flag]=chol(model.M);assert(flag==0);
    B(:,:,k)=model.M\model.G;
    mismatch(k)=max(abs(model.L-X(15:16,k)));
    % 另取与实测左右腿长相容的双支撑工作点，只影响响应估计，不改 K 的输入。
    xg=X(1:14,k);v=X(15:16,k).*cos(xg([5 7]));
    xg(11)=atan2(v(1)-v(2),2*p.b);xg(13)=mean(v)*cos(xg(11));
    [~,geom]=wbr14_plant(xg,u(:,k),p);
    assert(max(abs(geom.L-X(15:16,k)))<1e-10);
    Bg(:,:,k)=geom.M\geom.G;
end
assert(all(isfinite(B),'all'));
rawH=toHip(u,map);
wheel=any(abs(u(1:2,:))>W,1);
hip=any(abs(rawH)>T,1) | any(abs(u(3:4,:))>T,1);
conflict=wheel | hip;
assert(isequal(wheel,logical(X(46,:))) && nnz(hip)==104 && nnz(conflict)==11662);
clip=u;
clip(1:2,:)=max(-W,min(W,u(1:2,:)));
clip(3:4,:)=max(-T,min(T,u(3:4,:)));
clipH=max(-T,min(T,toHip(clip,map)));
% 独立区间交集核对保摆矩时允许的高度误差，不设整腿轴力下界。
swing=clip;
f0=(T-map(9:12,:)-map(13:16,:)+map(5:8,:).*clip([3 3 4 4],:))./map(1:4,:);
f1=f0-2*T./map(1:4,:);
lo=reshape(max(reshape(min(f0,f1),2,[]),[],1),2,n);
hi=reshape(min(reshape(max(f0,f1),2,[]),[],1),2,n);
assert(all(lo<=hi,'all'));
swing(5:6,:)=max(lo,min(hi,swing(5:6,:)));
clip=effective(clip(1:2,:),clipH,map);
actual=effective(X(39:40,:),X(41:44,:),map);
raw=[u;map;reshape(B,42,n);reshape(Bg,42,n)];
[y,models]=wbr14_d2_native('allocate',X(1:38,:),[W;T]);
modelError=max(abs(models-raw(23:end,:)),[],'all');
fprintf('C++ vs MATLAB M inverse G max abs %.4g\n',modelError);
assert(modelError<1e-7);
bad=find(y(11,:)~=double(conflict));
if ~isempty(bad)
    fprintf('D2 status mismatch: %d frames. First samples [session index status iterations]\n',numel(bad));
    j=bad(1:min(8,end));disp([group(j);i0(j);y(11:12,j)]');
    save(fullfile(out,'diagnostic.mat'),'raw','bad','X','conflict','B','Bg','p','-v7');
end
z=y(1:6,:);h=y(7:10,:);
assert(all(isfinite(y),'all') && max(abs(z(1:2,:)),[],'all')<=W && ...
    max(abs(z(3:4,:)),[],'all')<=T && max(abs(h),[],'all')<=T);
assert(isequal(y(11,:),double(conflict)) && isequal(z(:,~conflict),u(:,~conflict)));
assert(max(abs(toHip(z,map)-h),[],'all')<1e-7);
assert(max(abs(effective(z(1:2,:),h,map)-z),[],'all')<1e-6);
assert(any(z(5:6,:)<-150,'all') && any(z(5:6,:)>150,'all'));
daD2=reshape(pagemtimes(B,reshape(z-u,6,1,n)),7,n);
daClip=reshape(pagemtimes(B,reshape(clip-u,6,1,n)),7,n);
height=reshape(pagemtimes(B(7,:,:),reshape(swing-u,6,1,n)),1,n);
assert(all(abs(daD2(5:6,:))<=abs(daClip(5:6,:))+1e-7,'all'));
assert(all(abs(daD2(7,:))<=max(abs(daClip(7,:)),abs(height))+1e-7));
daG=reshape(pagemtimes(Bg,reshape(z-u,6,1,n)),7,n);
baseG=reshape(pagemtimes(Bg,reshape(clip-u,6,1,n)),7,n);
heightG=reshape(pagemtimes(Bg(7,:,:),reshape(swing-u,6,1,n)),1,n);
assert(all(abs(daG(5:6,:))<=abs(baseG(5:6,:))+1e-7,'all'));
assert(all(abs(daG(7,:))<=max(abs(baseG(7,:)),abs(heightG))+1e-7));
[worst,stationary]=oracle(raw,y,p,clip,swing);
fprintf('D2 frames=%d, conflicts=%d, hip=%d, feasible unchanged=%d, solver fallback=%d\n',...
    n,nnz(conflict),nnz(hip),nnz(~conflict),nnz(y(11,:)==2));
fprintf('QP max normalized error %.4g; KKT max %.4g; iterations max %d; time ns median, p99, max ',...
    worst,stationary,max(y(12,:)));fprintf(' %.4g',prctile(y(14,conflict),[50 99 100]));fprintf('\n');
% 保留所有触限拍的逐拍对照。原始请求超限与分配后压边是不同的诊断量。
names=["historic","clip","D2"];schemes={actual,clip,z};hips={X(41:44,:),clipH,h};
masks={valid & any(X(46:48,:)~=0,1),valid & conflict,valid & hip,valid & X(48,:)>0,...
    valid & abs(X(11,:))>=10*pi/180,valid & wheel & ~hip,valid & X(45,:)==1,...
    group==1 & i0>=43443 & i0<43756,group==1 & i0>=59227 & i0<59571,...
    group==1 & i0>=75519 & i0<76798};
labels=["hits","conflict","hip","oldFloor","highRoll","wheelOnly","driveExtract",...
    "roll11593","pitch27688","end1279"];
rows=cell(numel(masks),3);
for j=1:3
    v=schemes{j};tau=hips{j};
    da=reshape(pagemtimes(B,reshape(v-u,6,1,n)),7,n);
    for i=1:numel(masks)
        q=masks{i};delta=v(:,q)-u(:,q);err=da(:,q);
        rms=@(x)sqrt(mean(x.^2,'all'));
        rows{i,j}=table(names(j),labels(i),nnz(q),rms(err(5,:)),rms(err(6,:)),rms(err(3:4,:)),...
            rms(err(7,:)),rms(err(1,:)),rms(err(2,:)),rms(delta(3:4,:)),rms(delta(5:6,:)),...
            nnz(any(v(1:2,q).*u(1:2,q)<-1e-8,1)),nnz(any(abs(tau(:,q))>=T-1e-6,1)),...
            min(v(5:6,q),[],'all'),max(v(5:6,q),[],'all'),max(abs(tau(:,q)),[],'all'),...
            'VariableNames',{'mode','section','ticks','pitchAccRms','rollAccRms','swingAccRms',...
            'heightAccRms','speedAccRms','yawAccRms','tbRms','forceRms','wheelReversed','hipAtLimit',...
            'minF','maxF','peakHip'});
    end
end
report=vertcat(rows{:});writetable(report,fullfile(out,'allocation.csv'));
V=[group;i0;X(52,:);double(valid);X(46:48,:);double(hip);mismatch;u;z;h;y(11:14,:)];
heading={'session0','index0','segment','validHip','wheel','oldHip','oldFloor','newHip','lengthMismatch',...
    'rawWL','rawWR','rawBL','rawBR','rawFL','rawFR','wL','wR','bL','bR','fL','fR','lf','lb','rf','rb',...
    'status','iterations','cost','solverNs'};
writetable(array2table(V','VariableNames',heading),fullfile(out,'per-frame.csv'));
disp(report(ismember(report.section,["conflict","hip","highRoll"]),:))
end

function h=toHip(v,map)
h=map(1:4,:).*v([5 5 6 6],:)-map(5:8,:).*v([3 3 4 4],:)+map(9:12,:)+map(13:16,:);
end

function v=effective(w,h,map)
v=[w;zeros(4,size(w,2))];
for j=1:2
    k=2*j-1;idx=k:k+1;
    a=map(idx,:);b=-map(idx+4,:);r=h(idx,:)-map(idx+8,:)-map(idx+12,:);
    det=a(1,:).*b(2,:)-a(2,:).*b(1,:);assert(all(abs(det)>eps));
    v(4+j,:)=(r(1,:).*b(2,:)-r(2,:).*b(1,:))./det;
    v(2+j,:)=(a(1,:).*r(2,:)-a(2,:).*r(1,:))./det;
end
end

function [worst,stationary]=oracle(raw,y,p,clip,swing)
% 独立求解全体冲突的 KKT 条件，另抽样与 MATLAB quadprog 比较。
s=[p.wheelLimit;p.wheelLimit;18;18;100;100];
w=[.25;.125;1;1;4;4;.5];reg=[1;1;1;1;.5;.5];
C=[eye(4) zeros(4,2);zeros(4,6)];
opts=optimoptions('quadprog','Algorithm','active-set','Display','off',...
    'ConstraintTolerance',1e-10,'OptimalityTolerance',1e-10);
worst=0;stationary=0;num=0;
for k=find(y(11,:)==1)
    r=raw(:,k);B=reshape(r(23:64),7,6).*s';G=reshape(r(65:106),7,6).*s';
    H=diag(reg)+B'*diag(w./max(sum(B.^2,2),eps))*B;
    H=(H+H')*.5;
    for leg=1:2
        j=2*leg-1:2*leg;
        C(j+4,[leg+2 leg+4])=[-r(j+10),r(j+6)];
    end
    limit=[s(1:2);p.hipLimit*ones(6,1)];
    extra=[zeros(4,1);r(15:18)+r(19:22)];
    q=r(1:6)./s;z=y(1:6,k)./s;
    start=clip(:,k)./s;
    body=[B(5:7,:);G(5:7,:)];body=body./vecnorm(body,2,2);
    priority=[body;-body];
    bound=abs(priority*(start-q));
    hRows=[3 6 9 12];
    bound(hRows)=max(bound(hRows),abs(priority(hRows,:)*(swing(:,k)./s-q)));
    A=[[C;-C].*s';priority];b=[limit-extra;limit+extra;priority*q+bound];
    assert(max(A*z-b)<2e-7 && abs((z-q)'*H*(z-q)-y(13,k))<1e-7);
    tight=A*z>=b-1e-7;lambda=lsqnonneg(A(tight,:)',H*(q-z));
    stationary=max(stationary,norm(H*(z-q)+A(tight,:)'*lambda,inf));
    if mod(k,113)==0 || any(abs(C(5:8,:)*r(1:6)+extra(5:8))>p.hipLimit)
        [v,~,flag]=quadprog(H,-H*q,A,b,[],[],[],[],start,opts);
        assert(flag>0);worst=max(worst,norm(v-z,inf));num=num+1;
    end
end
fprintf('Independent quadprog samples %d\n',num);
assert(worst<2e-7 && stationary<2e-7);
end
