function c = wbr14_weights(p,w)
% 相对原表缩放。顺序：roll、roll速、高度、轴向力、摆角速、轮矩、横滚高度整组尺度。
% 第 8 项可选，单独调整俯仰角权重。
if numel(w)==7, w(8)=1; end
assert(numel(w)==8 && all(w>0) && all(isfinite(w)));
c = p;
c.Q = p.Q*diag([1 1 1 1 1 w(5) 1 w(5) w(8) 1 w(7)*[w(1:3) 1]]);
c.R = p.R*diag([w(6) w(6) 1 1 w(7)*[w(4) w(4)]]);
end
