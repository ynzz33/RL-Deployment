function result=wbr14_j2_replay(modes,writeModes,tag)
% 固定测量输入，不声称反事实闭环轨迹。可选输出 C++ 逐拍对照向量。
if nargin<1,modes=["J1","Zero","Alloc","Origin","Position","YawLock","Yaw","Wheel","Travel","Turn","Projected","Merged","MergedA","MergedP"];end
if nargin<2,writeModes=strings(0);end
if nargin<3,tag="counterfactual";end
if isstruct(modes),configs=modes;modes=[configs.name];else,configs=arrayfun(@wbr14_j2_options,modes);end
assert(numel(modes)>=2 && modes(1)=="J1" && modes(2)=="Zero",'先按原始日志还原 J1，再以 Zero 为新方案的对照');
[p,bank,folder,X,starts,keys]=wbr14_j2_data();
n=size(X,2);q=false(1,n);q(starts(1:end-1))=true;
half=@(m) .5*(m(1,:)-m(2,:));
common=@(m) .5*(m(1,:)+m(2,:));
rootmean=@(m) sqrt(mean(m.^2,'all'));
neutral=all(X([16 18],:)==0,1);motion=~neutral;
ref=abs(X(15,:))>0 & neutral;
rows=cell(numel(modes),4);
G=zeros(6,14,n);
for k=1:n,G(:,:,k)=wbr14_lookup(bank,X(29:30,k),X([5,7],k),1);end
for i=1:numel(modes)
    c=configs(i);
    U=zeros(6,n);Z=U;H=zeros(4,n);D=zeros(11,n);s=[];
    staged=c.longitudinal || c.heading || c.projection;
    for k=1:n
        if q(k)
            s=[];
            route=struct('valid',true,'route',"Normal",'session',k,'generation',0,'landed',false,'rlHandover',false);
        end
        if staged
            [U(:,k),Z(:,k),H(:,k),s,D(:,k)]=wbr14_j2_handoff(X(:,k),G(:,:,k),c,s,p,route);
        else
            [U(:,k),Z(:,k),H(:,k),s,D(:,k)]=wbr14_j2_step(X(:,k),G(:,:,k),c,s,p);
        end
    end
    sent=[Z(1:2,:);H];
    assert(all(isfinite([U;Z;H;D]),'all') && max(abs(H),[],'all')<=40 && max(abs(Z(1:2,:)),[],'all')<=p.wheelLimit);
    if modes(i)=="J1"
        fprintf('J1 replay raw max per channel ');fprintf(' %.7g',max(abs(U-X(49:54,:)),[],2));fprintf('\n');
        assert(max(abs(U-X(49:54,:)),[],'all')<1e-4 && max(abs(sent-X(55:60,:)),[],'all')<1e-4);
        base=sent;raw=U;
    end
    if any(writeModes==modes(i))
        f=fopen(fullfile(folder,"ref_"+modes(i)+".dat"),'w','ieee-le');assert(f>=0);
        cleanup=onCleanup(@()fclose(f));
        assert(fwrite(f,[U;Z;H;D],'double')==27*n);clear cleanup
    end
    if modes(i)=="Zero",zero=sent;rawZero=U;end
    if i<=2
        delta=sent-base;reference="J1";
    else
        delta=sent-zero;reference="Zero";
        raw=rawZero;
    end
    unconstrained=~any(abs(raw(1:2,:))>p.wheelLimit,1);
    if any(modes(i)==["Alloc","Projected"])
        assert(isequal(sent(:,unconstrained),zero(:,unconstrained)),'未触限时分配器应透明');
    end
    if ~staged && modes(i)~="J1" && ~c.allocate && ~c.yawLock && ~c.position
        assert(isequal(sent(:,motion),zero(:,motion)));
    end
    sections=["all","nonzero","free","locked"];masks={true(1,n),motion,neutral&~ref,ref};
    for j=1:4
        m=masks{j};
        rows{i,j}=table(modes(i),sections(j),reference,nnz(m),nnz(D(1,m)),nnz(D(2,m)),...
            rootmean(common(delta(1:2,m))),rootmean(half(delta(1:2,m))),rootmean(delta(3:6,m)),...
            max(abs(delta(1:2,m)),[],'all'),max(abs(delta(3:6,m)),[],'all'),max(abs(H(:,m)),[],'all'),...
            nnz(D(8,m)),nnz(D(9,m)),nnz(D(10,m)),nnz(D(11,m)),nnz(any(abs(delta(:,m))>1e-8,1)),...
            'VariableNames',{'mode','section','reference','ticks','captured','yawLocked','meanWheelDelta','diffWheelDelta','hipDeltaRMS',...
            'wheelDeltaPeak','hipDeltaPeak','hipPeak','wheelSat','hipConflict','floor','projected','changed'});
    end
    fprintf('%s changed %d wheel peak delta %.3f hip peak %.3f wheel limits %d hip %d floor %d\n',...
        modes(i),rows{i,1}.changed,rows{i,1}.wheelDeltaPeak,rows{i,1}.hipPeak,rows{i,1}.wheelSat,rows{i,1}.hipConflict,rows{i,1}.floor);
end
assert(numel(keys)==numel(starts)-1);
result=vertcat(rows{:});writetable(result,fullfile(folder,tag+".csv"));
end
