function p = wbr14_config()
% 24.650 kg 旧车，双支撑离线模型。单位 m、kg、s、rad。无设备、无固件导出。
% q = [s yaw thetaL thetaR pitch roll H]，x 按 [q1 dq1 ... q7 dq7] 排列。
% u = [TwL TwR TBL TBR FL FR]'，腿前摆正，Tp=-TB，F 是补偿前的有效总轴力。
root = fileparts(fileparts(fileparts(fileparts(mfilename('fullpath')))));
p.out = fullfile(root,'out','lqr14');
p.dt = .001;
p.g = 9.81;
p.mb = 20.534;
p.ml = 1.408;
p.mw = .650;
p.b = .212755;
p.r = .0525;
p.c = .01863;
p.Iw = .000785;
p.pitch = .470224494;
p.yaw = .49037341 - 2*p.b^2*(p.ml+p.mw); % 匹配原第五式，轮自转另计
p.mu = p.mw+p.Iw/p.r^2;
p.roll = .45;                        % 剩余项假设，不含本模型显式平动项
p.sweep = [.15 .30 .45 .60 .75];     % 真实对象的假设值，设计仍固定 p.roll
p.damping = 8;
p.hipLimit = 40;
p.wheelLimit = 6*(15.3333333/19.2);
p.upper = .21;
p.lower = .25;
p.delay = 0;                          % 整拍命令迟延，仅用于离线试验
p.springScale = 1;                    % 实物相对固定补偿模型的比例
p.gravityScale = 1;
assert(abs(p.mb+2*(p.ml+p.mw)-24.65)<1e-12);

% d0ce098：从实际 C++ 读取十态拟合系数、四态反馈和两组权重，避免维护第二套 K。
src = fullfile(root,'src','control','portable_board');
c10 = fileread(fullfile(src,'lqr_gain_big.cpp'));
c4 = fileread(fullfile(src,'roll_height_model.cpp'));
machine = fileread(fullfile(root,'src','robot','config','board_parameters.cpp'));
p.gainID = 'big_wheelleg-sjtu5-20261112-1135';
assert(contains(c10,p.gainID) && contains(c10,'poly33'),'请复核十态表变更');
p.Q = diag([weights(c10,'Q\s*:\s*diag\(\[([^\]]+)\]',10);weights(c4,'Q=\[([^\]]+)\]',4)]);
p.R = diag([weights(c10,'R\s*:\s*diag\(\[([^\]]+)\]',4);weights(c4,'R=\[([^\]]+)\]',2)]);
t = regexp(c10,'K_sym\[\s*(\d+)\]\s*=\s*([^;]+);','tokens');
assert(numel(t)==40);
p.poly = zeros(40,10);
for i=1:40
    line = regexprep(t{i}{2},'\s','');
    v = regexp(line,'[+-]?[\d.]+(?:[eE][+-]?\d+)?(?=F)','match');
    assert(numel(v)==10 && str2double(t{i}{1})==i-1);
    p.poly(i,:) = str2double(v);
end
p.K4 = reshape(constants(c4,'value\.K,([^;]+);',8),4,2)';
p.spring = constants(machine,'machine_spring_leg3\s*=\s*\{([^;]+);',10);
p.gravity = reshape(constants(machine,'gravity_nodes_big\[\]\s*=\s*\{([^;]+);',51),3,[])';
p.grid = p.gravity(:,1);
assert(max(abs(p.grid-(.15:.01:.31)'))<1e-10);

% 本车 Leg3 等效髋轴惯量，旧车 a0fb9e8 tools/matlab/reference/leg3_leg_data.m
% 第 4 列的有效 17 行。质心距离、偏角与直连工程的重力表同源。
Ihip = [.01320078273 .01330738064 .01341587473 .01352706998 ...
    .0136415662890 .01375981819 .01388217522 .01400890984 ...
    .01414023708 .01427632855 .01441732272 .01456333241 ...
    .0147144504 .01487075369 .0150323068 .01519916419 .01537137233]';
d = p.gravity(:,3).*cos(p.gravity(:,2));
Ic = Ihip-p.ml*p.gravity(:,3).^2;
assert(all(Ic>0));
p.inertia = Ic;
% C² 样条用于动能的一、二阶导数。重力补偿仍用原表线性插值。
s = spline(p.grid,[d Ic]');
p.coef = s.coefs;
assert(all(p.sweep>0) && p.roll>0);
end

function v = weights(buf,pat,n)
s = regexp(buf,pat,'tokens','once');
v = sscanf(s{1},'%f');
assert(numel(v)==n && all(v>0));
end

function v = constants(buf,pat,n)
s = regexp(buf,pat,'tokens','once');
v = str2double(regexp(s{1},'[+-]?[\d.]+(?:[eE][+-]?\d+)?(?=[fF])','match'));
assert(numel(v)==n && all(isfinite(v)));
end
