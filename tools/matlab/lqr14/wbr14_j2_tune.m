function [report,configs]=wbr14_j2_tune()
% 仅在局部残差模型比较 MergedP 的外环参数。前三段做选择，其余段只验证。
[~,~,folder]=wbr14_j2_data();
out=fullfile(folder,'05_联合调参');
base=wbr14_j2_options("MergedP");
assert(base.longitudinal && base.heading && base.allocate && base.projection && ...
    ~base.historical && base.speedScale==.15);
assert(isequal([base.positionRate base.speedLead base.yawGain base.yawRate],[.5 1 .6 .25]));

% 以偏航阶段的 Rate1 为中心，每次只加大一项。最后一行检查纵向两项的耦合。
mode=["MergedP";"Rate1";"Pull";"Brake";"Heading";"PullBrake"];
values=[.50 1.0 .60 .25
        .50 1.0 .60 1
        .75 1.0 .60 1
        .50 1.2 .60 1
        .50 1.0 .80 1
        .75 1.2 .60 1];
fields={'positionRate','speedLead','yawGain','yawRate'};
configs=repmat(base,1,numel(mode));
for i=1:numel(mode)
    configs(i).name=mode(i);
    for j=1:numel(fields)
        configs(i).(fields{j})=values(i,j);
    end
end

primary=["E09","C07","E05"];
validation=["P08","P09","P13","P16","P17","B07","E06","P06","C04","D02","E07"];
events=[primary validation];
report=wbr14_j2_local(configs,events,[0 6],20,out);
assert(height(report)==2*numel(events)*numel(mode));
report.primary=ismember(report.event,primary);
writetable(struct2table(configs),fullfile(out,'configs.csv'));
writetable(report,fullfile(out,'tune.csv'));
assert(~any(report.exit),'存在脱离局部近似的片段，请先检查 tune.csv');
end
