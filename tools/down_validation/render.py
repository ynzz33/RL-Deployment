"""Render actual saved MuJoCo poses for the two named diagnostic runs."""
from pathlib import Path
import sys, csv,json
import numpy as np
import mujoco as mj
import imageio_ffmpeg as ff
from PIL import Image,ImageDraw,ImageFont
from plant import init_model
train,out=map(Path,sys.argv[1:])
cases=json.loads((out/'cases.json').read_text())
font=ImageFont.truetype('C:/Windows/Fonts/msyh.ttc',20)
bold=ImageFont.truetype('C:/Windows/Fonts/msyhbd.ttc',25)
pics=[]
for item in (cases[0],cases[5]):
    name=item['case']
    records=list(csv.DictReader((out/(name+'.csv')).open()))
    poses=np.load(out/(name+'.npz'))['qpos']
    m,d,*_=init_model(train,item['spawn'])
    m.vis.global_.offwidth=960
    m.vis.global_.offheight=540
    cam=mj.MjvCamera()
    cam.type=mj.mjtCamera.mjCAMERA_FREE
    cam.azimuth=98
    cam.elevation=-13
    cam.distance=2.72
    opt=mj.MjvOption()
    opt.geomgroup[3]=0
    writer=ff.write_frames(str(out/(name+'.mp4')),(960,540),fps=25,codec='libx264',macro_block_size=2,output_params=['-pix_fmt','yuv420p','-movflags','faststart'])
    writer.send(None)
    view=Image.new('RGB',(960,540))
    stop='落稳交接' if item['walk'] else '未完成交接'
    try:
        with mj.Renderer(m,height=540,width=960) as renderer:
            for i in range(0,len(poses),4):
                r=records[i]; k=i+1
                d.qpos[:]=poses[i]
                mj.mj_forward(m,d)
                cam.lookat[:]=(d.qpos[0]*.85+.14,0,.36)
                renderer.update_scene(d,camera=cam,scene_option=opt)
                img=Image.fromarray(renderer.render())
                draw=ImageDraw.Draw(img)
                step='接近'
                for field,tag in [('first','第一沿后减速'),('mid','中间低台'),('second','越过第二沿'),('floor','最终地面接触')]:
                    if item[field] and k>=item[field]:step=tag
                if r['model']=='walk':step='Walk 停车'
                if r['stop']=='bottom':step='沿后非轮接触'
                draw.rectangle((0,0,960,76),fill='#102332')
                draw.text((20,6),f"{r['model'].upper()}   {step}",font=bold,fill='#64e6c0')
                draw.text((20,43),f"{float(r['sec']):.2f} s     机高指令 {float(r['cmd_h']):.3f} m      速度指令 {float(r['cmd_vx']):.2f} m/s      交接计数 {r['stable_ticks']} / 50",font=font,fill='white')
                draw.rectangle((0,503,960,540),fill='#102332')
                draw.text((20,506),f"本地 MuJoCo 闭环仿真   ·   Down v8 800 → Walk 4400   ·   {stop}",font=font,fill='white')
                writer.send(np.asarray(img).tobytes())
                if i==0 or step!=prev:
                    if item['spawn']==1 and step in ['第一沿后减速','中间低台','越过第二沿','最终地面接触','Walk 停车']:pics.append(img.copy())
                prev=step
            if item['spawn']==2:pics.append(img.copy())
    finally:writer.close()
    print(name,i+1,flush=True)
sheet=Image.new('RGB',(1440,1215))
for j,pic in enumerate(pics[:6]):sheet.paste(pic.resize((720,405)),(j%2*720,j//2*405))
sheet.save(out/'sequence.jpg',quality=93)
