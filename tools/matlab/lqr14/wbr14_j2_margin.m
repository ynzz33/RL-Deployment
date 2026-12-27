function result=wbr14_j2_margin(modes,tag)
% 已驻车时的局部增量检查。围绕相容姿态，以数值微分复核外环的等效斜率。
% 用冻结 K，不对切换、饱和、接触或离地作稳定性承诺。离线测量时延作为压力条件。
if nargin<1,modes=["Zero" "Merged" "MergedP"];end
if nargin<2,tag="margin";end
[p,b,folder]=wbr14_j2_data();
if isstruct(modes),opts=modes;modes=[opts.name];else,opts=arrayfun(@wbr14_j2_options,modes);end
heightList=[.14 .15 .19 .235 .27 .31 .33];
poses=[heightList' heightList' zeros(length(heightList),2);.15 .16 .05 -.01;.24 .23 .1 .05;.33 .32 -.07 .04];
lags=[0 0;1 3;1 6;1 9];
rows=cell(numel(modes)*size(poses,1)*numel(p.sweep)*size(lags,1),1);n=0;
for i=1:size(poses,1)
    L=poses(i,1:2)';theta=poses(i,3:4)';
    [x,u]=wbr14_point(L,theta,p);K=wbr14_lookup(b,L,theta,1);
    row=wbr14_j2_model_input(x,x,x,L,u(5:6),5,0,p);
    for j=1:numel(modes)
        c=opts(j);mode=modes(j);
        before=row;before(16)=.1;
        [~,~,~,hist]=wbr14_j2_step(before,K,c,[],p);
        [~,~,~,hist]=wbr14_j2_step(row,K,c,hist,p);
        G=zeros(6,14);
        for k=1:14
            dx=zeros(size(row));dx(k)=1e-6;
            if k==1,dx(34)=dx(k);end
            if k==2,dx(35)=dx(k);end
            a=wbr14_j2_step(row+dx,K,c,hist,p);z=wbr14_j2_step(row-dx,K,c,hist,p);
            G(:,k)=(z-a)/2e-6;
        end
        if mode=="Zero",assert(norm(G-K,'fro')<1e-5);end
        for I=p.sweep
            plant=p;plant.roll=I;lin=wbr14_linear(x,u,plant);
            for v=1:size(lags,1)
                wheelLag=lags(v,1);hipLag=lags(v,2);
                F=delayed(lin,G,wheelLag,hipLag);
                rho=max(abs(eig(F)));
                n=n+1;
                rows{n}=table(mode,i,L(1),L(2),I,wheelLag,hipLag,rho,'VariableNames', ...
                 {'mode','pose','L','R','rollInertia','wheelDelay','hipDelay','rho'});
            end
        end
    end
end
result=vertcat(rows{:});writetable(result,fullfile(folder,tag+".csv"));
for mode=modes
    q=result.rho(result.mode==mode);
    fprintf('%s %d/%d local points rho<1, worst %.9f\n',mode,nnz(q<1),length(q),max(q));
end
end

function F=delayed(m,G,wd,hd)
[base,U]=wbr14_loop(m,G,0);
if wd==0 && hd==0,F=base;return;end
n=18+2*wd+4*hd;F=zeros(n);F(1:18,1:18)=base;
at=18;
for i=1:2
    if i==1,d=wd;idx=1:2;else,d=hd;idx=3:6;end
    if d==0,continue;end
    len=numel(idx);last=at+(d-1)*len+(1:len);
    F(1:14,1:18)=F(1:14,1:18)-m.Bd(:,idx)*U(idx,:);
    F(1:14,last)=m.Bd(:,idx);
    F(at+(1:len),1:18)=U(idx,:);
    if d>1,F(at+len+(1:(d-1)*len),at+(1:(d-1)*len))=eye((d-1)*len);end
    at=at+d*len;
end
end
