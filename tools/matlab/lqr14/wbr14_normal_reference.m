function [s,weight,h,phase]=wbr14_normal_reference(v,cmd,yaw,h)
% 正常平衡的本拍输入，单位 m/s、rad/s。按 1 ms 推进，与 lqr14_normal.hpp 对应。
if isempty(h)
    h=struct('driven',false,'extra',0,'quiet',0,'relative',0);
end
s=0;weight=1;
if cmd~=0 || yaw~=0
    h.driven=true;h.extra=0;h.quiet=0;h.relative=0;
    phase=1;
    return
end
if h.driven
    h.extra=min(h.extra+.01,.20*min(abs(v),.90));
    if v~=0,weight=1+h.extra/abs(v);end
end
if h.quiet<50
    if abs(v)<=.05,h.quiet=h.quiet+1;else,h.quiet=0;end
else
    h.relative=h.relative+.001*v;
    s=h.relative;
end
phase=2+(h.quiet==50);
end
