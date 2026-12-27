function data=wbr14_stop_loads(p,b,base,w)
% 固定参数后的附加验证。用负的高度广义力、独立中间惯量和非对称测角误差。
% 弹簧及腿重误差作用于全程，-50 N 和测角偏差自松杆起加入；无真实负载辨识。
[H,V,I]=ndgrid([.194 .239 .28],[0 1.34 -2.61],[.30 .60]);
rows=cell(numel(H),2);opts={base,w};labels=["R2" "R3"];
for j=1:numel(H)
    a=p;a.delay=1;a.roll=I(j);a.springScale=1.05;a.gravityScale=.95;
    [t,~]=wbr14_stop_fixture(a,b,base,H(j),V(j),8+6*(V(j)==0),0);
    t.condition=2*sign(a.roll-p.roll);
    t.angleBias=sign(t.condition)*[.018;-.012];
    t.load(7,:)=-50;
    for i=1:2
        r=wbr14_stop_metrics(a,b,t,opts{i},labels(i));
        r.caseId=j;rows{j,i}=r;
    end
    if mod(j,6)==0, fprintf('Downward load %d/%d\n',j,numel(H));end
end
data=struct2table(vertcat(rows{:}));
end
