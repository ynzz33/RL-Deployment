function [bank,margin] = wbr14_follow_verify(p,original,C,o)
% 比较精确 K、插值 K、修正后 K，检查静止和反向条件。
assert(isequal(C.n,original.n) && isequal(C.angle,original.angle) && ...
    isequal(C.length,original.length) && C.roll==original.roll);
bank=C;
bank.K=original.K;
bank.K(:,:,4)=C.K;
assert(max(C.rho(:))<1,'未修改交叉项的精确离散增益存在失稳点');
margin=wbr14_follow_margin(p,bank,o);
assert(all(margin.rho<1),'候选增益在抽样工作点的冻结闭环不稳定');
% 对照首轮误差、动作和精度。诊断分支关闭时不得更改原始输出。
cases=wbr14_cases(p);
for i=[1 7 9 11]
    [~,t]=wbr14_sim(p,original,cases(i),"StockQR");
    [~,ref]=wbr14_sim(p,original,cases(i),"StockQR",2,wbr14_option(0,0,1,0,1,1));
    assert(isequaln(t.state,ref.state) && isequaln(t.req,ref.req));
end
% 原轴向反馈与变换后的共/差模分量在独立输入上比较。
K=wbr14_lookup(bank,[.208;.267],[.13;-.045],4);
T=wbr14_axial(K,o);
assert(isequal(K(1:4,:),T(1:4,:)) && isequal(K(5:6,11:14),T(5:6,11:14)));
assert(norm([1 1]*T(5:6,1:10)-o.common*[1 1]*K(5:6,1:10))<1e-10);
assert(norm([1 -1]*T(5:6,1:10)-o.diff*[1 -1]*K(5:6,1:10))<1e-10);
end
