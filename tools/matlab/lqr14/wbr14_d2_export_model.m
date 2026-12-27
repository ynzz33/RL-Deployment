function wbr14_d2_export_model(path)
% 从现有 60 mm 模型导出静态质量参数与质心/惯量分段系数。不重新拟合 K 或气弹簧。
p=wbr14_config();assert(p.r==.060 && isequal(size(p.coef),[32 4]));
f=fopen(path,'w','n','UTF-8');assert(f>=0);
cleanup=onCleanup(@()fclose(f));
fprintf(f,'// From wbr14_config.m via wbr14_d2_export_model.m. SI units.\n');
names={'mb','ml','mw','mu','pitch','yaw','roll','r','b','c'};
for i=1:numel(names)
    fprintf(f,'constexpr double %s = %.17g;\n',names{i},p.(names{i}));
end
fprintf(f,'// Pairs of cubic coefficients for centroid and inertia, 0.15:0.01:0.31 m.\n');
fprintf(f,'constexpr double coef[32][4] = {\n');
fprintf(f,'    {%.17g, %.17g, %.17g, %.17g},\n',p.coef');
fprintf(f,'};\n');
end
