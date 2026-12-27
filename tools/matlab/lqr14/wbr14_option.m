function o = wbr14_option(move,lead,angle,support,common,diff)
% 依次为行驶位移误差倍率、位置参考提前修正时间、原腿角参考比例、
% 模型静力份额、运动与俯仰状态到轴力的共模和差模比例。均为离线候选参数。
o=struct('move',move,'lead',lead,'angle',angle,'support',support,'common',common,'diff',diff,'park',1);
end
