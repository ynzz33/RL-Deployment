function K=wbr14_near_stock_gain(r,lengths,angles,previousLength)
% 旧 10+4 的主反馈 + 同一 7 自由度模型求出的交叉反馈，输入单位 m、rad。
% lengths 为实际测量。previousLength 为旧 K 更新逻辑实际使用的左右腿长。
if nargin<4,previousLength=lengths;end
K=wbr14_legacy(previousLength,r.config)+wbr14_lookup(r.bank,lengths,angles,1);
end
