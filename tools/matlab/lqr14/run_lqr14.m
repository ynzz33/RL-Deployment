function results = run_lqr14(mode,nominal,sweep)
% RUN_LQR14 旧车双支撑方案 B。入口 run_lqr14()；快速单元检验 run_lqr14("check")。
% 例：run_lqr14("full",.45,[.15 .30 .45 .60 .75])，两类惯量均为剩余项 kg·m²。
% MATLAB R2024b + Control System Toolbox。所有运行均不发设备命令，不导出控制程序。
arguments
    mode (1,1) string {mustBeMember(mode,["full","check"])} = "full"
    nominal double {mustBeReal,mustBeFinite,mustBePositive} = []
    sweep double {mustBeReal,mustBeFinite,mustBePositive} = []
end
p = wbr14_config();
if ~isempty(nominal), assert(isscalar(nominal)); p.roll=nominal; end
if ~isempty(sweep), assert(isvector(sweep)); p.sweep=sweep(:)'; end
p.sweep=unique([p.sweep p.roll]);
results = struct('config',p,'checks',wbr14_check(p),'reference',wbr14_reference(p));
[results.probe,results.forecast] = wbr14_coupling(p);
if mode=="check"
    disp(results.forecast);
    return
end

% 全量运行始终从当前参数生成，避免读取旧试验遗留增益。
[~,results.linear] = wbr14_tune(p);
[results.tuned,results.selection] = wbr14_select(p,results.linear);
results.bank = wbr14_bank(p,results.tuned);
results.lookup = wbr14_check_bank(p,results.bank);
results.margin = wbr14_margin(p,results.bank,results.tuned);
[results.trials,results.traces,results.sensitivity] = wbr14_trials(p,results.bank);
results = wbr14_report(results);
end
