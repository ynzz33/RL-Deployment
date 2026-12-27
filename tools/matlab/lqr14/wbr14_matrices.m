function [curves,matrix] = wbr14_matrices(p,tuned,bank)
% 保留可审阅的 14 态对象和离散增益。表只供试验，不生成板端控制数据。
heights = p.grid;
curves = table;
for H=heights'
    [x,u] = wbr14_trim(H,p);
    [~,g] = wbr14_plant(x,u,p);
    curves=[curves;table(H,g.M(6,6)-p.roll,g.M(6,6),g.M(7,7),u(5),g.M(2,2), ...
        'VariableNames',{'height','rollTrans','rollTotal','heaveMass','forcePerLeg','yawTotal'})]; %#ok<AGROW>
end

% 每个状态/输入/Riccati 结果都按行列名标识，避免将 G、B 和 K 混读。
names = ["s","ds","yaw","dyaw","left","dleft","right","dright","pitch","dpitch","roll","droll","H","dH"];
inputs = ["TwL","TwR","TBL","TBR","FL","FR"];
poses = [.27 .27 0 0;.27 .27 .1 .1;.27 .27 .1 -.1;.24 .225 .085 -.045];
matrix = struct();
for i=1:size(poses,1)
    L=poses(i,1:2)'; theta=poses(i,3:4)';
    [x,u]=wbr14_point(L,theta,p);
    m=wbr14_linear(x,u,p);
    m.Klegacy=wbr14_legacy(L,p);
    m.Kjoint=wbr14_gain(m,tuned,false);
    m.Ksplit=wbr14_gain(m,tuned,true);
    m.Kinterpolated=wbr14_lookup(bank,L,theta,4);
    m.states=names; m.inputs=inputs;
    matrix.(sprintf('point%d',i))=m;
end
end
