function stats = wbr14_reference(p)
% 用旧车 sjtu5 五条平衡式重新解十态增益，检查当前 C++ 表的解析与坐标方向。
% 仅此回归使用旧分离动力学。H7 与参考工程均不是运行依赖。
err = zeros(17,17); rho = err;
for l = 1:17
    for r=1:17
        L = p.grid([l;r]); L = L(:);
        d = p.gravity([l;r],3).*cos(p.gravity([l;r],2));
        a = L-d; b = p.b; R = p.r;
        M = zeros(5); U = zeros(5,4); G = zeros(5,3);
        row = [l r];
        for j=1:2
            M(j,j) = p.mu*L(j)+p.ml*d(j);
            M(j,2+j) = p.ml*a(j)*d(j)-p.inertia(row(j));
            U(j,[j 2+j]) = [1+L(j)/R -1];
            G(j,j) = -(p.ml*a(j)+p.mb*L(j)/2)*p.g;
        end
        M(3,:) = [repmat(p.mu+p.ml+p.mb/2,1,2) (p.ml*a+p.mb*L/2)' 0];
        U(3,1:2) = 1/R;
        M(4,:) = [repmat((p.mu+p.ml)*p.c,1,2) p.ml*a'*p.c -p.pitch];
        U(4,:) = [p.c/R p.c/R 1 1]; G(4,3) = -p.mb*p.g*p.c;
        Iz = p.yaw+2*b^2*(p.mw+p.ml);
        t = Iz/(2*b)+p.Iw*b/R^2;
        M(5,:) = [t -t Iz/(2*b)*[L(1) -L(2)] 0];
        U(5,1:2) = [b/R -b/R];
        % 输出从轮心加速度转髋轴，后摆正转前摆正。
        S = [.5 .5 L'/2 0;[-1 1 -L(1) L(2) 0]/(2*b);zeros(3,2) diag([-1 -1 1])];
        A = zeros(10); B = zeros(10,4);
        A(1:2:end,2:2:end) = eye(5);
        A(2:2:end,[5 7 9]) = S*(M\G)*diag([-1 -1 1]);
        B(2:2:end,:) = S*(M\U);
        E = expm(p.dt*[A B;zeros(4,14)]);
        Ad=E(1:10,1:10); Bd=E(1:10,11:14);
        ideal = dlqr(Ad,Bd,p.Q(1:10,1:10),p.R(1:4,1:4));
        K = wbr14_legacy(L,p); K = K(1:4,1:10);
        err(l,r) = max(abs(ideal-K),[],'all');
        rho(l,r) = max(abs(eig(Ad-Bd*K)));
    end
end
A = [0 1 0 0;zeros(1,4);0 0 0 1;0 0 0 -8/25.544];
B = [0 0; p.b/.578 -p.b/.578;0 0;1/25.544 1/25.544];
E = expm(p.dt*[A B;zeros(2,6)]);
K = dlqr(E(1:4,1:4),E(1:4,5:6),p.Q(11:14,11:14),p.R(5:6,5:6));
stats = struct('maxK10',max(err(:)),'maxK4',max(abs(p.K4-K),[],'all'),'maxRho10',max(rho(:)));
fprintf('Original gains: max |dK10| %.8g, |dK4| %.8g, rho %.8g\n',stats.maxK10,stats.maxK4,stats.maxRho10);
assert(stats.maxK10<.022 && stats.maxK4<1e-5 && stats.maxRho10<1);
end
