"""Decode layout6118 or6119 with explicit schema. Standard library, no interpolation; output never overwrites."""
import argparse,csv,math,struct,zlib
from pathlib import Path

def frames(data,layout=6118):
    pos=0
    while True:
        tail=data.find(b'\x00\x00\x80\x7f',pos)
        if tail<0:return
        pos=tail+1;start=tail-160
        if start<0:continue
        v=struct.unpack_from('<40f',data,start)
        if v[38]!=layout or not all(map(math.isfinite,v)):continue
        payload=data[start:tail]
        if zlib.crc32(payload[:144]+bytes(8)+payload[152:])!=(int(v[36])|(int(v[37])<<16)):continue
        yield v
        pos=tail+4

def derive(v,side):
    q=v[4+8*side]+math.pi;r=v[8+8*side];lu=.21;lg=.25
    ax,ay=lu*math.cos(q),lu*math.sin(q);bx,by=lu*math.cos(r),lu*math.sin(r)
    dx,dy=bx-ax,by-ay;n=math.hypot(dx,dy)
    if n<=1e-6:raise ValueError('coincident geometry')
    h=math.sqrt(lg*lg-n*n/4);px,py=(ax+bx)/2-h*dy/n,(ay+by)/2+h*dx/n
    length=math.hypot(px,py);theta=math.atan2(py,px);pa=math.atan2(py-ay,px-ax);pb=math.atan2(py-by,px-bx)
    sab=math.sin(pa-pb)
    if abs(sab)<1e-6 or length<.001:raise ValueError('singular geometry')
    sf,sb=math.sin(q-pa),math.sin(r-pb)
    a=-lu*math.sin(theta-pb)*sf/sab;b=lu*math.cos(theta-pb)*sf/(length*sab)
    c=lu*math.sin(theta-pa)*sb/sab;d=-lu*math.cos(theta-pa)*sb/(length*sab);det=a*d-b*c
    if abs(det)<1e-6:raise ValueError('singular force map')
    tf,tr=v[6+8*side],v[10+8*side];vf,vr=v[5+8*side],v[9+8*side]
    return [length,(length-v[28+side])*1000,math.remainder(math.pi/2-theta,2*math.pi),a*vf+c*vr,b*vf+d*vr,(d*tf-b*tr)/det,(a*tr-c*tf)/det]

HEADER=['online_can_state_mask','state_mask','fault_mask','sequence']
for motor in ['lf','lr','rf','rr']:
    HEADER += [motor+'_angle_rad',motor+'_speed_rad_s',motor+'_feedback_torque_Nm',motor+'_requested_torque_Nm']
HEADER += ['lf_feedback_age_us','lr_feedback_age_us','rf_feedback_age_us','rr_feedback_age_us','strategy','valid_mask','point_index','stable_elapsed_ms','left_target_m','right_target_m','elapsed_ms','phase','reason','trial','left_actual_angle_rad','right_actual_angle_rad','crc_low16','crc_high16','layout','board_ms','trial_time_s']
for side in ['left','right']:
    HEADER += [side+'_'+name for name in ['length_m','error_mm','swing_rad','length_speed_m_s','swing_speed_rad_s','axial_N','swing_Nm']]
HEADER += ['sequence_gap_before']

def header_for_layout(layout):
    """Return column names for the selected historical wire layout."""
    header = list(HEADER)
    if layout in (6119, 6132):
        header[26:30] = ['speed_level_index', 'swing_speed_target_rad_s', 'swing_travel_rad', 'tested_side']
    if layout in (6120, 6121, 6131, 6132, 6133):
        header[34:36] = ['left_integral_force_N', 'right_integral_force_N']
    if layout in (6121, 6133):
        header[26:28] = ['half_sweep_index', 'length_speed_target_m_s']
    if layout in (6131, 6132, 6133):
        header[25] = 'sysid_flags'
    return header

def main():
    p=argparse.ArgumentParser();p.add_argument('source',type=Path);p.add_argument('output',type=Path);p.add_argument('--layout',type=int,choices=[6118,6119,6120,6121,6131,6132,6133],default=6118);args=p.parse_args()
    count=bad_geometry=total_gaps=0;previous=None
    with args.output.open('x',encoding='utf-8-sig',newline='') as f:
        w=csv.writer(f);w.writerow(header_for_layout(args.layout))
        for v in frames(args.source.read_bytes(),args.layout):
            try:extra=derive(v,0)+derive(v,1)
            except (ValueError,ZeroDivisionError):extra=[float('nan')]*14;bad_geometry+=1
            if args.layout in (6119,6132):
                extra[1]=extra[8]=float('nan')  # no length target in old swing identification
            gap=0 if previous is None else max(0,(int(v[3])-previous)%(1<<24)-1);previous=int(v[3])
            total_gaps += gap
            w.writerow(list(v)+[v[30]/1000]+extra+[gap]);count+=1
    print('layout:',args.layout,'CRC-valid rows:',count,'sequence gaps:',total_gaps,
          'geometry-invalid rows:',bad_geometry,'columns:',len(HEADER))
if __name__=='__main__':main()
