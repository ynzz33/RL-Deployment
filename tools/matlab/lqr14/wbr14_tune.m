function [tuned,report] = wbr14_tune(p)
% 用名义剩余惯量求 K，在不同“真实”惯量和延迟下评分。不让控制器知晓测试实体参数。
% 两个原独立 LQR 的整体成本尺度各自任意。合并后先以 4.79 Nm 和约 113 N
% 的代表性输入代价等量级为参考，550*4.79^2/(1e-4*113^2)≈1e4。
% 同时缩放 Q4 和 R_F。直立解耦工况的独立四态 K 保持不变。
[qr,qd,qh,rf,ql,rw,scale] = ndgrid([.5 1 2 4],[.5 1 2 4],[1 2],[.5 1 2], ...
    [.8 1],[1 1.3],[3000 10000 30000 100000]);
choices = [qr(:),qd(:),qh(:),rf(:),ql(:),rw(:),scale(:)];
n = size(choices,1);
% 非零摆角为局部线性化点，代价只针对同一轨迹的增量。没有将该点强行视作平衡点。
poses = [.18 .18 0 0;.25 .25 0 0;.29 .29 0 0; ...
    .245 .245 .10 .10;.25 .23 .09 -.07];
design = cell(size(poses,1),1);
cases = cell(size(poses,1),3);
inertias = [min(p.sweep) p.roll max(p.sweep)];
for i=1:size(poses,1)
    [x,u] = wbr14_point(poses(i,1:2)',poses(i,3:4)',p);
    design{i} = wbr14_linear(x,u,p);
    for j=1:3
        realp = p; realp.roll = inertias(j);
        cases{i,j} = wbr14_linear(x,u,realp);
    end
end

% 离散 Lyapunov 累积代价。用固定的初始偏差协方差，原权重行作分母。
[X,U] = wbr14_cost();
init = [.03 .18 .03 .3 .05 .2 .05 .2 .035 .25 .045 .3 .014 .12].^2;
loss = inf(n,numel(cases)*2); rho = zeros(n,1);
base = find(all(choices==[1 1 1 1 1 1 10000],2));
for k=1:n
    candidate = wbr14_weights(p,choices(k,:));
    c = 0;
    for i=1:numel(design)
        K = wbr14_gain(design{i},candidate,false);
        for j=1:3
            for delay=0:1
                c = c+1;
                [F,D] = wbr14_loop(cases{i,j},K,delay);
                r = max(abs(eig(F)));
                rho(k) = max(rho(k),r);
                if r>=1, continue, end
                W = blkdiag(X,zeros(size(F,1)-14))+D'*U*D;
                V = dlyap(F',W);
                loss(k,c) = init*diag(V(1:14,1:14))*p.dt;
            end
        end
    end
end
assert(isscalar(base) && all(isfinite(loss(base,:))),'参考设计不稳定，需单独分析');
rel = loss./loss(base,:);
avg = mean(rel,2); worst = max(rel,[],2);
score = .65*avg+.35*worst;
[best,idx] = min(score);
assert(isfinite(best));
tuned = wbr14_weights(p,choices(idx,:));
report = array2table([choices avg worst score rho], 'VariableNames', ...
    {'Qroll','QrollRate','Qheight','Rforce','QlegRate','Rwheel','axisScale','meanRel','maxRel','score','maxRho'});
report = sortrows(report,'score');
fprintf('Weight sweep: %d candidates x %d cases. Nominal remaining inertia %.3f\n',n,c,p.roll);
disp(report(1:3,:));
end
