function [test,a] = wbr14_stop_fixture(p,bank,base,H,v,duration,condition)
% 第三轮关心普通松杆减速，所有算法复用同一实际入场状态，保留实际速度和越域标记。
[t,k,a]=wbr14_stop_test(p,H,v,duration,condition);
test=cut(t,k:numel(t.time));
if k>1
    pre=cut(t,1:k-1);
    pre.snapshot=true;
    [r,t1]=wbr14_sim(a,bank,pre,"StockQR",2,base);
    assert(r.status=="ok",'预跑未完成');
    test.initial=t1.final;
    test.preOutside=r.outsideLengthMs+r.outsideAngleMs;
    if isfield(t,'angleBias')
        sensed=t1.state([5 7],:)+t.angleBias;
        test.preOutside=test.preOutside+nnz(any(abs(sensed)>bank.angle(end),1));
    end
else
    test.preOutside=0;
end
test.request=v;
test.condition=condition;
end

function t=cut(t,i)
t.time=(0:numel(i)-1)*(t.time(2)-t.time(1));
t.speed=t.speed(i); t.yaw=t.yaw(i); t.command=t.command(i);
t.height=t.height(:,i); t.load=t.load(:,i);
end
