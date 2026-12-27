function result=wbr14_j2_stress(modes,outputDir)
% 确定性合成压力输入。只检查算式、约束和历史，不代表姿态或可达动作。
if nargin<1,modes=["MergedA","MergedP"];end
[p,bank,folder]=wbr14_j2_data();
if nargin>=2,folder=outputDir;end
N=4096;
X=zeros(62,N);G=zeros(6,14,N);Ltab=[.14 .235 .33 .35];
for i=1:N
    tick=mod(i-1,256);h=Ltab(1+mod(floor((i-1)/256),4));
    L=[h+.006*sin(i*.11);h-.005*sin(i*.09)];
    theta=[.28*sin(i*.07);.31*cos(i*.13)];
    [x,~]=wbr14_point(L,theta,p);
    x(2)=.6*sin(.15*i);x(3)=atan2(sin(.03*i),cos(.03*i));x(4)=1.2*cos(i*.02);
    x([6 8])=[7*sin(.031*i);7*cos(.037*i)];
    x(9)=.32*sin(.06*i);x(10)=3*cos(.09*i);
    if tick>=128 && tick<192,x(2)=.01;x([5 7])=[.08;-.09];end
    y=x;y(1)=.05*sin(.1*i);
    goal=zeros(14,1);goal(3)=x(3);goal(13)=h;
    if tick<64,goal(2)=2;elseif tick<96,goal(4)=-1.6;end
    % 通过真实五连杆雅可比、物理补偿和受控外载组合覆盖合成冲突。
    force=[220+450*sin(i*.049);200+450*cos(i*.051)];
    row=wbr14_j2_model_input(x,y,goal,L,force,1.5,.02*sin(.3*i),p);
    X(1:47,i)=row;X(48,i)=h;X(61:62,i)=[tick*p.dt;tick];
    G(:,:,i)=wbr14_lookup(bank,L,x([5 7]),1);
end
write_data(fullfile(folder,"stress-frames.dat"),X);
rows=cell(length(modes),1);
for im=1:length(modes)
    c=wbr14_j2_options(modes(im));
    V=zeros(27,N);s=[];
    for i=1:N
        if X(62,i)==0,s=[];end
        route=struct('valid',true,'route',"Normal",'session',1,'generation',floor((i-1)/256),'landed',false,'rlHandover',false);
        [u,z,tau,s,d]=wbr14_j2_handoff(X(:,i),G(:,:,i),c,s,p,route);
        V(:,i)=[u;z;tau;d];
        assert(max(abs(z(1:2)))<=p.wheelLimit+1e-12 && max(abs(tau))<=p.hipLimit && ...
            max(abs(z(3:4)))<=p.hipLimit+1e-8 && d(10)==0);
        map=reshape(X(36:47,i),4,3);
        check=map(:,1).*z([5 5 6 6])-map(:,2).*z([3 3 4 4])+map(:,3);
        assert(max(abs(check-tau))<1e-8);
        if d(8)==0 && d(9)==0 && d(10)==0,assert(isequal(u,z));end
    end
    assert(all(isfinite(V),'all') && nnz(V(27,:))>0 && nnz(V(24,:))>0);
    write_data(fullfile(folder,"stress-"+modes(im)+".dat"),V);
    rev=nnz(any(V(1:2,:).*V(7:8,:)<-1e-12,1));
    rows{im}=table(modes(im),N,nnz(V(24,:)),nnz(V(25,:)),nnz(V(26,:)),nnz(V(27,:)),rev, ...
        'VariableNames',{'mode','samples','wheelSat','hipConflict','floor','projected','reversedWheel'});
end
result=vertcat(rows{:});disp(result);
writetable(result,fullfile(folder,'stress-summary.csv'));
end
function write_data(file,x)
f=fopen(file,'w','ieee-le');assert(f>=0);
clean=onCleanup(@()fclose(f));
assert(fwrite(f,x,'double')==numel(x));
end
