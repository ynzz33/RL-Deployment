function report=wbr14_stop_check(p,b,base,w)
% 切片入口必须逐点复现含一拍延迟的完整入场、松杆和滤波历史。
info=zeros(4,5);
for i=1:4
    conditions=[0 1 -1 0]; speed=[-1 2 -3 1]; cond=conditions(i);
    H=.235; if i==2,H=.275;end
    [test,k,a]=wbr14_stop_test(p,H,speed(i),4,cond);
    [t,~]=wbr14_stop_fixture(p,b,base,H,speed(i),4,cond);
    ctrl=w;
    if i==1,ctrl=base;else,ctrl.stop.start=k;end
    [~,all]=wbr14_sim(a,b,test,"StockQR",2,ctrl);
    if i~=1,ctrl.stop.start=1;end
    [~,tail]=wbr14_sim(a,b,t,"StockQR",2,ctrl);
    assert(isequaln(all.state(:,k:end),tail.state) && isequaln(all.req(:,k:end),tail.req));
    assert(isequaln(all.effective(:,k:end),tail.effective));
    [~,half]=wbr14_sim(a,b,t,"StockQR",4,ctrl);
    dx=max(abs(half.state-tail.state),[],2);
    info(i,:)=[speed(i),cond,dx(1),dx(9)*180/pi,dx(11)*180/pi];
    assert(dx(1)<.005 && max(dx([9 11]))<.001,'积分精度不足，检查切换时刻');
end
report=array2table(info,'VariableNames',{'speed','condition','maxPosDiff','pitchDiffDeg','rollDiffDeg'});
disp(report);
end
