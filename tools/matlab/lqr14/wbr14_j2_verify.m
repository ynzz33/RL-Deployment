function r=wbr14_j2_verify(scope)
% J2/PullBrake 单一复算入口。只写本机日志目录的报告及独立 C++ 回放向量。
% 先在离线交接目录用 python prepare_inputs.py 准备已核验的测量；无需运行设备。
if nargin<1,scope="quick";end
scope=string(scope);assert(isscalar(scope) && any(scope==["quick","full"]));
[~,~,folder]=wbr14_j2_data();
modes=["J1","Zero","MergedP","PullBrake"];
c=wbr14_j2_options("PullBrake");
assert(~c.historical && c.longitudinal && c.heading && c.projection && c.allocate);
r=struct('parameters',c);
writetable(struct2table(c),fullfile(folder,'selected.csv'));
r.frames=wbr14_j2_replay(modes,modes,"selected-frames");
r.stress=wbr14_j2_stress(["MergedA","MergedP","PullBrake"]);
r.poles=wbr14_j2_margin(modes(2:end),"selected-poles");
assert(max(r.poles.rho)<1 && all(r.frames.hipPeak<=40+1e-8));
assert(r.stress.reversedWheel(r.stress.mode=="PullBrake")==0);
assert(all(r.frames.hipConflict==0 & r.frames.floor==0));
r.transition=wbr14_j2_handoff_test("PullBrake");
writetable(r.transition,fullfile(folder,'selected-handoff.csv'));
if scope=="full"
    events=["E09","C07","E05","P08","P09","P13","P16","P17","B07","E06","P06","C04","D02","E07"];
    r.local=wbr14_j2_local(modes,events,[0 6],20,fullfile(folder,'06_独立复核'));
    r.free=wbr14_j2_free(modes(2:end),[0 -1 1],"selected-free");
end
end
