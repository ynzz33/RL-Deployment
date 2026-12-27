function check = wbr14_check_bank(p,bank)
% 分别沿四轴插值，验证角度和长度的权重没有互换；再检查离网格闭环。
B = bank;
[a,b,c,d] = ndgrid(B.length,B.length,B.angle,B.angle);
B.K = zeros(84,numel(a));
B.K(1:5,:) = [a(:) b(:) c(:) d(:) a(:).*b(:).*c(:).*d(:)]';
pts = [.211 .254 -.074 .163;.29 .227 .108 -.015;.15 .31 .2 -.2;.221 .176 -.134 .041];
for i=1:size(pts,1)
    t = pts(i,:)';
    K = wbr14_lookup(B,t(1:2),t(3:4),1);
    assert(norm(K(1:5)'-[t;prod(t)],inf)<1e-12,'错误的插值轴顺序');
end
z = [.23;.23]; t = [0;0];
K = wbr14_lookup(bank,z,t,2);
S = wbr14_lookup(bank,z,t,1);
assert(max(abs(K-S),[],'all')<1e-5 && norm(K(5:6,1:10),'fro')<1e-5);
p.Q(11:14,11:14) = p.Q(11:14,11:14)*1e4;
p.R(5:6,5:6) = p.R(5:6,5:6)*1e4;
check = zeros(size(pts,1),3);
for i=1:size(pts,1)
    z = pts(i,1:2)'; t = pts(i,3:4)';
    [x,u] = wbr14_point(z,t,p);
    m = wbr14_linear(x,u,p);
    exact = wbr14_gain(m,p,false);
    K = wbr14_lookup(bank,z,t,2);
    check(i,:) = [max(abs(K-exact),[],'all'),norm(K-exact,'fro')/norm(exact,'fro'),max(abs(eig(m.Ad-m.Bd*K)))];
end
assert(all(isfinite(check(:))) && check(3,2)<1e-10);
disp('Off-grid: max|dK| / relFro / spectral radius'); disp(check);
end
