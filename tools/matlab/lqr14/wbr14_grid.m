function bank = wbr14_grid(p,lengths,angles)
% 轴顺序：左长、右长、左世界摆角、右世界摆角。权重由最低位开始展开。
n = [numel(lengths) numel(lengths) numel(angles) numel(angles)];
stride = cumprod([1 n(1:3)]);
assert(max(abs(diff(lengths,2)))<1e-12 && max(abs(diff(angles,2)))<1e-12);
bits = fliplr(dec2bin(0:15,4)-'0');
f = zeros(1,17);
for j=1:numel(f)
    [~,u] = wbr14_trim(p.grid(j),p);
    f(j) = u(5);
end
bank = struct('n',n,'origin',[lengths(1);lengths(1);angles(1);angles(1)], ...
    'step', [repmat(lengths(2)-lengths(1),2,1);repmat(angles(2)-angles(1),2,1)], ...
    'stride',stride,'corner',stride*bits','F',f,'length',lengths,'angle',angles,'roll',p.roll);
end
