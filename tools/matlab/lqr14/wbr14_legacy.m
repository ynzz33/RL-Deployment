function K = wbr14_legacy(L,p)
% d0ce098 实际 poly33 表，按 [状态×4+输出] 排列。仅对调度自变量取表端。
a = min(.31,max(.15,L(1)));
b = min(.31,max(.15,L(2)));
K = zeros(6,14);
K(1:4,1:10) = reshape(p.poly*[1;a;b;a*a;a*b;b*b;a^3;a*a*b;a*b*b;b^3],4,10);
K(5:6,11:14) = p.K4;
end
