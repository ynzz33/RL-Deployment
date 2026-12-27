function [sError,vRef,h]=wbr14_j2_longitudinal(row,h,c)
% 单拍纵向参考。原始 row 和本次激活的历史 h（首拍 []）输入，返回
% x(1) 相对误差 m、goal(2) 速度 m/s 和历史。调用方固定 goal(1)=0。
if isempty(h)
    h=struct('travelled',false,'locked',false,'origin',row(34));
end
vRef=row(16);
sError=0;
if vRef~=0 || row(18)~=0
    % 行驶或转向立即释放旧位置，保留原始运动速度指令。
    h.travelled=true;
    h.locked=false;
    h.origin=row(34);
    return
end
if ~h.travelled
    % 起身沿用零目标基线的相对位置，首次操纵前不附加制动。
    sError=row(1);
    return
end

v=row(2);
if ~h.locked
    % 双回中即制动，沿用原速度与腿姿态捕获条件。锁定当拍误差为零，
    % 制动距离不带入驻车回拉，随后锁点仅在下一次收到指令时释放。
    h.origin=row(34);
    h.locked=abs(v)<.15 && max(abs(row([5 7])))<=.15;
end
sError=row(34)-h.origin;
% 制动与驻车共用连续奇函数。低速斜率幅值 2*speedLead，
% 高速渐近 pi*speedLead*speedScale，避免中速过早失去增量阻尼。
vRef=-c.positionRate*sError-2*c.speedLead*c.speedScale*atan(v/c.speedScale);
end
