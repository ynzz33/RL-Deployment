function bank = wbr14_follow_bank(p,tuned,weights,coarse)
% 在同一名义对象上只改变位移/速度权重。初筛和全表复测分离。
% 每个候选存一页 6×14 K。全表与第一阶段相同的 ±0.4 rad 四维调度。
if coarse
    bank=wbr14_grid(p,.15:.04:.31,-.30:.1:.30);
else
    bank=wbr14_grid(p,.15:.02:.31,-.4:.1:.4);
end
n=bank.n; N=size(weights,1);
assert(p.roll==tuned.roll && size(weights,2)==2 && all(weights(:)>0));
X=eye(14); X([5 6 7 8],:)=X([7 8 5 6],:);
X([3 4 11 12],:)=-X([3 4 11 12],:);
K=zeros(84,prod(n),N); rho=zeros(prod(n),N);
opt=repmat(tuned,1,N);
for j=1:N
    opt(j).Q(1:2,1:2)=diag(diag(tuned.Q(1:2,1:2)).*weights(j,:)');
end
for i=1:prod(n)
    [a,b,c,d]=ind2sub(n,i);
    other=sub2ind(n,b,a,d,c);
    if other<i
        for j=1:N
            k=reshape(K(:,other,j),6,14);
            K(:,i,j)=reshape(k([2 1 4 3 6 5],:)*X,84,1);
        end
        rho(i,:)=rho(other,:);
        continue
    end
    [x,u]=wbr14_point([bank.length(a);bank.length(b)],[bank.angle(c);bank.angle(d)],p);
    m=wbr14_linear(x,u,p);
    for j=1:N
        [k,rho(i,j)]=wbr14_gain(m,opt(j),false);
        K(:,i,j)=k(:);
    end
end
bank.K=K; bank.rho=rho; bank.weights=weights;
assert(all(isfinite(K(:))));
end
