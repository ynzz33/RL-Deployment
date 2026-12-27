function K = wbr14_lookup(bank,L,theta,kind)
% 列主序四线性插值。截断仅用于调度坐标，几何与动力学使用实测值。
v = ([L;theta]-bank.origin)./bank.step;
v = min(bank.n'-1,max(0,v));
k = min(bank.n'-2,floor(v));
a = v-k;
w = [1-a(1);a(1)];
for j=2:4
    w = [(1-a(j))*w;a(j)*w];
end
idx = 1+bank.stride*k+bank.corner;
K = reshape(bank.K(:,idx,kind)*w,6,14);
end
