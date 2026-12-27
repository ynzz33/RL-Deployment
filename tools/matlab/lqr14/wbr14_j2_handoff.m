function [raw,z,hip,h,d]=wbr14_j2_handoff(row,K,c,h,p,f)
% 离线逐拍交接。前五项输入和输出同 wbr14_j2_step，h 为本函数独占历史，初值 []。
% f.route 为原选路名称，f.valid 表示本拍已有许可和有效 NORMAL 输入。
% f.session、generation 标识实际投入段，landed、rlHandover 是原流程单拍事件。
% 非 NORMAL 或无有效输入时返回空数组，表示本函数无候选，不代表零力矩指令。
if ~f.valid || f.route~="Normal"
    raw=[];z=[];hip=[];h=[];d=[];
    return
end
assert(~c.historical,'交接适配只用于 J2，历史 J1 对照请单独回放');
if isempty(h) || ~isequal(h.session,f.session) || h.generation~=f.generation || ...
        f.landed || f.rlHandover
    h=struct('session',f.session,'generation',f.generation,'yaw',row(3),'step',[]);
    % 同拍重建基准。后续 row(1) 必须由原流程已复位的相对位移积分提供。
    row(1)=0;
end
% 不继承日志中的旧参考。转向时跟随实测，回中后的捕获策略仍归 J2。
if row(18)~=0
    h.yaw=row(3);
end
row(15)=0;
row(17)=h.yaw;
[raw,z,hip,h.step,d]=wbr14_j2_step(row,K,c,h.step,p);
end
