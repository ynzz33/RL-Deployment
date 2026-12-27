function margin = wbr14_margin(p,bank,tuned)
% 网格之外检查名义增益、惯量失配、原滤波以及执行延迟。冻结极点不是切换稳定性证明。
% 采用确定性非均匀抽样，不用随机数或额外工具箱。
k = (1:72)';
mid = .169+.119*mod(k*sqrt(2),1);
dl = .013*sin(k*sqrt(5));
pts = [mid+dl mid-dl .29*sin(k*sqrt(3)) .27*cos(k*sqrt(7))];
pts = [pts;[p.grid p.grid zeros(17,2)]];
method = ["Trim10","Split","Full","SplitQR","FullQR","Unscaled"];
rows = zeros(size(pts,1)*numel(p.sweep)*numel(method)*2,10);
n=0;
for i=1:size(pts,1)
    L=pts(i,1:2)'; theta=pts(i,3:4)';
    [x,u] = wbr14_point(L,theta,p);
    model = wbr14_linear(x,u,p);
    K=zeros(6,14,numel(method)); K(:,:,1)=wbr14_legacy(L,p);
    for j=2:numel(method)
        K(:,:,j)=wbr14_lookup(bank,L,theta,j-1);
    end
    exact=wbr14_gain(model,tuned,false);
    rel=norm(K(:,:,5)-exact,'fro')/norm(exact,'fro');
    for I=p.sweep
        actual=p; actual.roll=I;
        plant=wbr14_linear(x,u,actual);
        for delay=0:1
            for j=1:numel(method)
                [F,~] = wbr14_loop(plant,K(:,:,j),delay);
                rho=max(abs(eig(F)));
                n=n+1;
                rows(n,:)=[i pts(i,:) I delay j rho rel];
            end
        end
    end
end
margin=array2table(rows,'VariableNames',{'point','L','R','thetaL','thetaR','Irest', ...
    'delayTicks','id','rho','fullQRinterpError'});
margin.method = reshape(method(margin.id),[],1);
margin.id=[];
for name=method
    idx=margin.method==name;
    fprintf('%s frozen samples %d, max rho %.9f, unstable %d\n',name,nnz(idx),max(margin.rho(idx)),nnz(margin.rho(idx)>=1));
end
assert(all(isfinite(margin.rho)));
end
