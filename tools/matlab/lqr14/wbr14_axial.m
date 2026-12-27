function K = wbr14_axial(K,option)
% 仅离线比较。保留轴向自身 4 态反馈，不改变原执行器的补偿和限幅。
if option.common==1 && option.diff==1
    return
end
c = option.common*.5*(K(5,1:10)+K(6,1:10));
d = option.diff*.5*(K(5,1:10)-K(6,1:10));
K(5,1:10)=c+d;
K(6,1:10)=c-d;
end
