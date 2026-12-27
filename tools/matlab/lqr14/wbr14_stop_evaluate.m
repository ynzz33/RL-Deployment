function r=wbr14_stop_evaluate(p,bank,base,option,out)
% 所有统计由同一份候选参数计算。测量误差只加在指定通道，按真实运动判分。
r=struct('config',p,'base',base,'option',option);
r.modes=wbr14_stop_local(p,bank,option);
writetable(r.modes,fullfile(out,'local.csv'));
r.checks=wbr14_stop_check(p,bank,base,option);
writetable(r.checks,fullfile(out,'checks.csv'));
[r.edges,r.regression]=wbr14_stop_edges(p,bank,base,option);
writetable(r.edges,fullfile(out,'edges.csv'));
writetable(r.regression,fullfile(out,'regression.csv'));
[r.data,r.traces]=wbr14_stop_trials(p,bank,base,option);
writetable(r.data,fullfile(out,'matched.csv'));
r.summary=wbr14_stop_summary(r.data);
writetable(r.summary,fullfile(out,'summary.csv'));
[r.transient,r.tests]=wbr14_stop_transient(p,bank,base,option);
writetable(r.transient,fullfile(out,'transient.csv'));
[r.heights,r.profile]=wbr14_stop_heights(p,bank,base,option);
writetable(r.heights,fullfile(out,'heights.csv'));
[r.parking,r.shown]=wbr14_stop_hold(p,bank,base,option);
writetable(r.parking,fullfile(out,'parking.csv'));
r.loads=wbr14_stop_loads(p,bank,base,option);
writetable(r.loads,fullfile(out,'loads.csv'));
[r.sensors,r.examples]=wbr14_stop_sensors(p,bank,base,option);
writetable(r.sensors,fullfile(out,'sensors.csv'));
save(fullfile(out,'data.mat'),'-struct','r');
end
