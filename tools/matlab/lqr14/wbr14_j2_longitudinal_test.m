function report=wbr14_j2_longitudinal_test()
% 只读 J1 数据。固定测量检查切换语义，局部扰动试验比较松杆后位移（m）。
[p,bank,folder,X,starts,keys]=wbr14_j2_data();
out=fullfile(folder,'01_驻车');
if ~isfolder(out),mkdir(out);end
c=wbr14_j2_options("PositionDamped");
check_transitions(c);
check_recording(X,starts,c);
ev=readtable(fullfile(folder,'..','20261227_5800H_LQR14_联合低权重','实车反馈与驻车复核',...
    'paired-parking.csv'),'TextType','string');
names=["E05","C07","E09","P08","P09","P13","P16","P17"];
rows=cell(numel(names)*4,1);
j=0;
for name=names
    event=ev(ev.id==name,:);
    g=find(keys==extractBefore(name,2));
    assert(height(event)==1 && event.startIndex>0 && event.endIndex<starts(g+1)-starts(g));
    ix=starts(g)+(event.startIndex:event.endIndex);
    Y=X(:,ix);
    before=X(:,ix(1)-1);
    assert(any(before([16 18])~=0) && all(Y([16 18],:)==0,'all'));
    t=prepare(Y,p,bank);
    for delay=[0 6]
        for candidate=[false true]
            r=simulate(Y,before,t,p,c,delay,candidate);
            r.event=name;
            j=j+1;
            rows{j}=r;
        end
    end
end
report=vertcat(rows{:});
writetable(report,fullfile(out,'longitudinal.csv'));
disp(report(report.hipDelay==0,{'event','mode','lockTick','span','travel','endPos','postSpan','endError','peakWheel','peakHip'}))
end

function check_transitions(c)
% 首次起身、纯转向、反向行驶、重新投入及里程坐标平移。
r=zeros(62,1);
r(34)=10;
r(15)=123;
[e,v,h]=wbr14_j2_longitudinal(r,[],c);
assert(e==0 && v==0 && ~h.locked);
r(16)=-.4;
[~,~,h]=wbr14_j2_longitudinal(r,h,c);
r(16)=0;
r(34)=11;
[e,v,h]=wbr14_j2_longitudinal(r,h,c);
assert(e==0 && v==0 && h.locked && h.origin==11);
r(34)=11.5;
[e,v,h]=wbr14_j2_longitudinal(r,h,c);
assert(e==.5 && v<0 && h.origin==11);
r(18)=1;
[e,v,h]=wbr14_j2_longitudinal(r,h,c);
assert(~h.locked && e==0 && v==0);
r(18)=0;
r(34)=13;
r(2)=.3;
[e,v,h]=wbr14_j2_longitudinal(r,h,c);
assert(e==0 && v<0 && ~h.locked);
r(34)=13.125;
[e,~,h]=wbr14_j2_longitudinal(r,h,c);
assert(e==0 && ~h.locked);
r(2)=0;
[e2,~,h]=wbr14_j2_longitudinal(r,h,c);
assert(h.locked && e2==e);
[~,v,h]=wbr14_j2_longitudinal(r,[],c);
assert(~h.locked && v==0);
end

function check_recording(X,starts,c)
n=size(X,2);
motion=0;
rise=0;
release=0;
locks=0;
for g=1:numel(starts)-1
    h=[];
    shifted=[];
    active=false;
    wasMoving=false;
    for i=starts(g):starts(g+1)-1
        r=X(:,i);
        old=h;
        [e,v,h]=wbr14_j2_longitudinal(r,h,c);
        assert(isfinite(e) && isfinite(v));
        r(34)=r(34)+32;
        r(15)=0;
        [es,vs,shifted]=wbr14_j2_longitudinal(r,shifted,c);
        assert(abs(es-e)<1e-10 && abs(vs-v)<1e-10 && shifted.locked==h.locked);
        moving=any(r([16 18])~=0);
        if moving
            active=true;
            motion=motion+1;
            assert(~h.locked && e==0 && v==r(16));
        elseif ~active
            rise=rise+1;
            assert(~h.locked && e==r(1) && v==r(16));
        else
            if wasMoving
                release=release+1;
                assert(e==0 && h.origin==X(34,i));
            end
            if old.locked
                assert(h.locked && old.origin==h.origin);
            elseif h.locked
                locks=locks+1;
                assert(abs(r(2))<.15 && max(abs(r([5 7])))<=.15);
            end
        end
        wasMoving=moving;
    end
end
fprintf('ticks %d, motion %d, initial %d, releases %d, fixed-input locks %d\n',...
    n,motion,rise,release,locks);
end

function t=prepare(Y,p,bank)
% 与共享 local 的时间步相同，仅传播相对 J1 的扰动。调度和映射逐拍取实测值。
n=size(Y,2);
t.K=zeros(6,14,n);
t.u=zeros(6,n);
t.stride=20;
t.A=zeros(14,14,ceil(n/t.stride));
t.B=zeros(14,6,ceil(n/t.stride));
base=wbr14_j2_options("J1");
for i=1:n
    r=Y(:,i);
    K=wbr14_lookup(bank,r(29:30),r([5 7]),1);
    t.K(:,:,i)=K;
    [raw,u,hip]=wbr14_j2_step(r,K,base,[],p);
    assert(max(abs([raw;u(1:2);hip]-r(49:60)))<1e-4);
    t.u(:,i)=u;
    if mod(i-1,t.stride)==0
        k=ceil(i/t.stride);
        m=wbr14_linear(r(1:14),u,p);
        t.A(:,:,k)=m.Ad;
        t.B(:,:,k)=m.Bd;
    end
end
end

function r=simulate(Y,before,t,p,c,delay,candidate)
% Zero 只做已改写纵向量后的原 K 和限幅计算，此对照不启动附加偏航逻辑。
zero=wbr14_j2_options("Zero");
[~,~,h]=wbr14_j2_longitudinal(before,[],c);
[~,~,~,s]=wbr14_j2_step(before,t.K(:,:,1),c,[],p);
n=size(Y,2);
delta=zeros(14,1);
lp=zeros(4,1);
idx=[4 10 12 14];
history=zeros(6,n);
a=zeros(8,n);
for i=1:n
    row=Y(:,i);
    lp=lp+[.6;.6;.01;.30].*(delta(idx)-lp);
    row(1:14)=row(1:14)+delta;
    row(idx)=Y(idx,i)+lp;
    row(34)=row(34)+delta(1);
    if candidate
        [row(1),row(16),h]=wbr14_j2_longitudinal(row,h,c);
        row(15)=0;
        [~,u,hip,~,d]=wbr14_j2_step(row,t.K(:,:,i),zero,[],p);
        locked=h.locked;
    else
        [~,u,hip,s,d]=wbr14_j2_step(row,t.K(:,:,i),c,s,p);
        locked=s.locked;
    end
    if d(9)
        map=reshape(row(36:47),4,3);
        for side=1:2
            ix=2*side-1:2*side;
            u([4+side 2+side])=[map(ix,1),-map(ix,2)]\(hip(ix)-map(ix,3));
        end
    end
    history(:,i)=u-t.u(:,i);
    du=history(:,i);
    if i<=delay
        du(3:6)=0;
    else
        du(3:6)=history(3:6,i-delay);
    end
    a(:,i)=[row(34)-Y(34,1);row(2);locked;d(3);max(abs(u(1:2)));max(abs(hip));d(8);row(9)];
    k=ceil(i/t.stride);
    delta=t.A(:,:,k)*delta+t.B(:,:,k)*du;
    assert(all(isfinite(delta)) && max(abs(delta([5 7 9 11])))<=.15 && abs(delta(13))<=.05,...
        '已超出 local 局部线性近似范围');
end
pos=a(1,:);
lock=find(a(3,:),1);
postSpan=NaN;
if isempty(lock)
    lock=NaN;
else
    postSpan=max(pos(lock:end))-min(pos(lock:end));
end
mode=["PositionDamped","AtanHold"];
r=table(mode(1+candidate),delay,n,lock-1,max(pos)-min(pos),sum(abs(diff(pos))),pos(end),...
    postSpan,a(4,end),a(2,end),max(abs(a(2,:))),max(a(5,:)),max(a(6,:)),sum(a(7,:)),max(abs(a(8,:)))*180/pi,...
    'VariableNames',{'mode','hipDelay','ticks','lockTick','span','travel','endPos','postSpan',...
    'endError','endV','peakV','peakWheel','peakHip','wheelSat','peakPitchDeg'});
end
