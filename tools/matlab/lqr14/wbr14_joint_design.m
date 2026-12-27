function wbr14_joint_design(spec)
% 每行为 [运动与俯仰代价比例 轴力代价 横滚相对代价 高度相对代价]。不加工求得的 K。
% 横滚与高度权重除以基础 R_F 后用新的 R_F 恢复单位，只有相对 Q/R 直接可比。
p=wbr14_config();
out=fullfile(p.out,'joint');
if ~isfolder(out),mkdir(out);end
for j=1:size(spec,1)
    s=spec(j,:);
    assert(numel(s)==4 && all(isfinite(s)) && all(s>0));
    c=p; c.Q(1:10,1:10)=s(1)*p.Q(1:10,1:10);
    c.R(5:6,5:6)=s(2)*eye(2);
    c.Q(11:14,11:14)=s(2)*diag([s(3) s(3) s(4) s(4)])*p.Q(11:14,11:14)/p.R(5,5);
    bank=wbr14_follow_bank(p,c,[1 1],false);
    assert(max(bank.rho,[],'all')<1 && isequal(size(bank.K),[84 6561]));
    tag=sprintf('joint_%g_%g_%g_%g',s);
    save(fullfile(out,[tag '.mat']),'bank','p','c','s');
    % 工具链保存 double 小端矩阵。无附加制动页、修正系数或主块拼接。
    payload=[p.dt;p.wheelLimit;p.hipLimit;bank.K(:)];
    [~,~,order]=computer;assert(order=='L');
    crc=java.util.zip.CRC32();crc.update(typecast(payload,'int8'));id=uint32(crc.getValue());
    f=fopen(fullfile(out,[tag '.bin']),'w','ieee-le');assert(f>=0);
    closeFile=onCleanup(@() fclose(f));
    assert(fwrite(f,'WL14J101','uint8')==8);
    assert(fwrite(f,[uint32(numel(payload)) id],'uint32')==2);
    assert(fwrite(f,payload,'double')==numel(payload));
    clear closeFile
    fprintf('%s CRC32 %08X, max nominal rho %.8f\n',tag,id,max(bank.rho(:)));
    for h=[.15 .235 .31]
        K=wbr14_lookup(bank,[h;h],[0;0],1);
        fprintf('  %.3f: %.3f %.3f %.3f %.3f\n',h,K(5,11:14));
    end
end
end
