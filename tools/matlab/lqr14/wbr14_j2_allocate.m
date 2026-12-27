function [z,tau,flags]=wbr14_j2_allocate(u,map,p,enabled)
% 输入与 J1 一致 [TwL TwR TBL TBR FL FR]，力矩 N·m，轴力 N。
% map 每行 [F系数 Tp系数 补偿矩]，顺序 LF LB RF RB，Tp = -TB。
% 只复用现有 ±40、轮矩上限和单腿 -10 N。先保轮矩均值，再用剩余量转向。
z=u;W=p.wheelLimit;T=p.hipLimit;
shift=max(0,-10-min(u(5:6)));
z(5:6)=u(5:6)+shift;
if enabled && any(abs(u(1:2))>W)
    common=min(W,max(-W,.5*(u(1)+u(2))));
    left=W-abs(common);
    diff=min(left,max(-left,.5*(u(1)-u(2))));
    z(1:2)=[common+diff;common-diff];
else
    z(1:2)=min(W,max(-W,u(1:2)));
end
z(3:4)=max(-T,min(T,u(3:4)));
tau=map(:,1).*z([5 5 6 6])-map(:,2).*z([3 3 4 4])+map(:,3);
conflict=any(abs(tau)>T);
if enabled && conflict
    for i=1:2
        rows=(2*i-1):(2*i);
        if ~any(abs(tau(rows))>T),continue;end
        % 在固定轴力下，前后髋给出 B 的两个区间。先投影整块可行域得到 F 范围，
        % 再选与目标最接近的 B。单独处理约束互不相容，不能对奇异映射硬求逆。
        a=map(rows,1);b=-map(rows,2);bias=map(rows,3);
        [F,B,ok]=project(a,b,bias,z(4+i),u(2+i),T);
        assert(ok,'本拍不存在同时满足原轴力下界和关节限幅的解');
        z(4+i)=F;z(2+i)=B;
        tau(rows)=a*F+b*B+bias;
    end
    assert(max(abs(tau))<=T+1e-8);
end
tau=min(T,max(-T,tau));
flags=[any(abs(u(1:2))>W);conflict||any(abs(u(3:4))>T);shift>0;enabled&&conflict];
end

function [F,B,ok]=project(a,b,c,F,B,T)
% aF + bB <= d。消去 B 后逐对求 F 的一维上下界。
a=[a;-a;0;0];b=[b;-b;1;-1];d=[T-c;T+c;T;T];
lo=-10;hi=inf;ok=true;
for j=1:6
    if b(j)==0
        [lo,hi]=intersect1(lo,hi,a(j),d(j));
    elseif b(j)>0
        for k=1:6
            if b(k)>=0,continue;end
            [lo,hi]=intersect1(lo,hi,a(k)*b(j)-a(j)*b(k),d(k)*b(j)-d(j)*b(k));
        end
    end
end
if lo>hi,ok=false;return;end
F=max(lo,min(hi,F));
lb=-T;ub=T;
for j=1:4
    if b(j)==0,continue;end
    [lb,ub]=intersect1(lb,ub,b(j),d(j)-a(j)*F);
end
if lb>ub+1e-8,ok=false;return;end
B=max(lb,min(ub,B));
end
function [lo,hi]=intersect1(lo,hi,a,d)
if a>0,hi=min(hi,d/a);elseif a<0,lo=max(lo,d/a);elseif d<0,hi=-inf;end
end
