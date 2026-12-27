function bank = wbr14_bank(p,tuned)
% MATLAB 离线调度。1 分离，2 等尺度联合，3 分离调权，4 联合调权，5 原始拼权诊断。
assert(tuned.roll==p.roll);
bank = wbr14_grid(p,.15:.02:.31,-.4:.1:.4);
q = wbr14_weights(p,[1 1 1 1 1 1 1e4]);
n = bank.n;
data = zeros(84,prod(n),5);
rho = zeros(prod(n),5);
X = eye(14);
X([5:6 7:8],:) = X([7:8 5:6],:);
X([3 4 11 12],:) = -X([3 4 11 12],:);
for i=1:prod(n)
    [a,b,c,d] = ind2sub(n,i);
    other = sub2ind(n,b,a,d,c);
    if other<i
        for j=1:5
            mirror = reshape(data(:,other,j),6,14);
            data(:,i,j) = reshape(mirror([2 1 4 3 6 5],:)*X,84,1);
        end
        rho(i,:) = rho(other,:);
        continue;
    end
    L = [bank.length(a);bank.length(b)]; t = [bank.angle(c);bank.angle(d)];
    [x,u] = wbr14_point(L,t,p);
    m = wbr14_linear(x,u,p);
    for j=1:5
        par = q;
        if j==3 || j==4, par = tuned; end
        if j==5, par = p; end
        [K,rho(i,j)] = wbr14_gain(m,par,j==1 || j==3);
        data(:,i,j) = K(:);
    end
end
assert(all(isfinite(data(:))));
bank.K = data;
bank.rho = rho;
fprintf('Frozen grid %d points; raw closed-loop unstable counts:',prod(n));
fprintf(' %d',sum(rho>=1,1)); fprintf('\n');
end
