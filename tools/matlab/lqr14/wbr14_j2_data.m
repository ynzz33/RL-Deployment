function [p,bank,logdir,X,starts,keys]=wbr14_j2_data()
% 只加载已部署的 J1。无需生成新 K、接收传感器或与实车连接。
g=wbr14_load_joint();
p=g.p;
folder=fullfile(p.out,'joint');
bank=g.bank;
f=fopen(fullfile(folder,'joint_0.7_3_0.01_0.4.bin'),'r','ieee-le');assert(f>=0);
clean=onCleanup(@()fclose(f));
assert(strcmp(char(fread(f,8,'*char')'),'WL14J101'));
n=fread(f,1,'uint32');crc=fread(f,1,'uint32');v=fread(f,inf,'double');
assert(n==numel(v) && isequal(v,[p.dt;p.wheelLimit;p.hipLimit;bank.K(:)]) && crc==hex2dec('DB35614C'));
check=java.util.zip.CRC32;check.update(typecast(v,'int8'));assert(check.getValue()==crc);
clear clean
logdir=fullfile(p.out,'..','..','..','日志与交接包_jetson','20261227_5800H_J2_驻车离线');
if nargout<4,return;end
f=fopen(fullfile(logdir,'j1-frames.dat'),'r','ieee-le');
assert(f>=0,'需先在本地交接目录运行 prepare_inputs.py');
clean=onCleanup(@()fclose(f));
X=fread(f,[62 inf],'double');
keys=["P" "B" "C" "D" "E"];starts=cumsum([1 13459 17227 40976 1313 26275]);
assert(size(X,2)==starts(end)-1 && all(isfinite(X),'all'));
assert(isequal([1 find(diff(X(62,:))~=1)+1],starts(1:end-1)));
end
