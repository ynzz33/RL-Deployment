function margin = wbr14_follow_margin(p,bank,option)
% 冻结增益和参考，只检验增量回路。行驶时第 1 维按速度差矩形积分推进。
k=(1:72)'; mid=.169+.119*mod(k*sqrt(2),1);dl=.013*sin(k*sqrt(5));
pts=[mid+dl mid-dl .29*sin(k*sqrt(3)) .27*cos(k*sqrt(7)); ...
     p.grid p.grid zeros(numel(p.grid),2)];
n=size(pts,1)*numel(p.sweep)*2;
r=zeros(n,9); j=0;
for i=1:size(pts,1)
    L=pts(i,1:2)'; angle=pts(i,3:4)';
    [x,u]=wbr14_point(L,angle,p);
    K=wbr14_axial(wbr14_lookup(bank,L,angle,4),option);
    for inertia=p.sweep
        actual=p;actual.roll=inertia;
        m=wbr14_linear(x,u,actual);
        m.Ad(1,:)=0; m.Ad(1,1:2)=[1 p.dt];m.Bd(1,:)=0;
        for delay=0:1
            F=wbr14_loop(m,K,delay);
            j=j+1;
            pole=max(abs(eig(F)));
            r(j,:)=[i pts(i,:) inertia delay pole max(real(eig(F)))];
        end
    end
end
margin=array2table(r,'VariableNames',{'point','left','right','thetaL','thetaR','Irest','delay','rho','realMax'});
fprintf('Cruise frozen |pole|max %.8f (%d unstable of %d)\n',max(margin.rho),nnz(margin.rho>=1),height(margin));
assert(all(isfinite(margin.rho)));
end
