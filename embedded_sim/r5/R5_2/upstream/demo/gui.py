"""Simplified live renderer reused from V1.1; only V0_1 trajectory, no replay."""
from .backend import *
import glfw,time,argparse

def main():
    p=argparse.ArgumentParser();p.add_argument('--model',choices=['r4_1'],default='r4_1')
    p.add_argument('--side',choices=['left','right']);p.add_argument('--pause-at',type=float,default=0);p.add_argument('--start-wall-time',type=float,default=0)
    args=p.parse_args();lib=PositionTrajectory()
    model_path=MODEL
    label='R4-1 OFFICIAL'
    config_label='self collision: official ON'
    b=Backend(lib,model_path);refdata=mujoco.MjData(b.model)
    state=dict(paused=False,fault='',resets=0,requests=0,model=label);inspection_paused=False
    assert glfw.init(),'GLFW initialization failed'
    mode=glfw.get_video_mode(glfw.get_primary_monitor());sw,sh=mode.size.width,mode.size.height
    width=min(1420,sw-70);height=min(900,sh-90);x=25
    if args.side:width=(sw-50)//2;x=10 if args.side=='left' else 30+width
    win=glfw.create_window(width,height,f'{label} | V0_1-R4_1 | LIVE MuJoCo | SIM_ONLY',None,None);assert win
    glfw.make_context_current(win);glfw.swap_interval(1);glfw.set_window_pos(win,x,25);glfw.show_window(win)
    camera=mujoco.MjvCamera();camera.azimuth=135;camera.elevation=-30;camera.distance=1.7
    opt=mujoco.MjvOption();opt.geomgroup[:]=[1,0,1,0,0,0];opt.sitegroup[:]=0
    scene=mujoco.MjvScene(b.model,maxgeom=3000);ctx=mujoco.MjrContext(b.model,mujoco.mjtFontScale.mjFONTSCALE_100)
    mouse=dict(x=0.,y=0.);accum=0.;last=time.monotonic();status_at=0.
    def reset():
        nonlocal b,refdata,accum,inspection_paused
        b=Backend(lib,model_path);refdata=mujoco.MjData(b.model);accum=0;inspection_paused=False
        state.update(paused=False,fault='',resets=state['resets']+1)
    def key(w,k,scan,action,mods):
        nonlocal accum
        if action!=glfw.PRESS:return
        state['requests']+=1;accum=0
        if k in (glfw.KEY_ESCAPE,glfw.KEY_Q):glfw.set_window_should_close(w,True)
        elif k in (glfw.KEY_SPACE,glfw.KEY_P,glfw.KEY_F6):state['paused']=not state['paused']
        elif k in (glfw.KEY_R,glfw.KEY_F5):reset()
    def cursor(w,x,y):
        ww,wh=glfw.get_window_size(w)
        if x<ww*.56 and y<wh-65 and glfw.get_mouse_button(w,glfw.MOUSE_BUTTON_LEFT)==glfw.PRESS:
            camera.azimuth-=.3*(x-mouse['x']);camera.elevation=float(np.clip(camera.elevation-.3*(y-mouse['y']),-85,-5))
        mouse.update(x=x,y=y)
    def scroll(w,x,y):camera.distance=float(np.clip(camera.distance*np.exp(-.1*y),.4,4))
    def click(w,button,action,mods):
        nonlocal accum
        if button!=glfw.MOUSE_BUTTON_LEFT or action!=glfw.PRESS:return
        x,y=glfw.get_cursor_pos(w);ww,wh=glfw.get_window_size(w)
        if not wh-58<=y<=wh-10:return
        state['requests']+=1;accum=0
        if x<ww/2:state['paused']=not state['paused']
        else:reset()
    glfw.set_key_callback(win,key);glfw.set_cursor_pos_callback(win,cursor);glfw.set_scroll_callback(win,scroll);glfw.set_mouse_button_callback(win,click)
    def box(x,y,w,h,color):mujoco.mjr_rectangle(mujoco.MjrRect(int(x),int(y),int(w),int(h)),*color)
    def text(x,top,w,h,value):mujoco.mjr_overlay(mujoco.mjtFont.mjFONT_NORMAL,mujoco.mjtGridPos.mjGRID_TOPLEFT,mujoco.MjrRect(int(x),int(top-h),int(w),int(h)),value,'',ctx)
    print('V0_1_LIVE_GUI_OPENED',label,flush=True)
    try:
        while not glfw.window_should_close(win):
            now=time.monotonic();dt=now-last;last=now;glfw.poll_events()
            if b.tick>=19000:state['paused']=True;accum=0
            ready=time.time()>=args.start_wall_time
            if ready and not state['paused'] and not state['fault']:
                accum+=min(dt,.1)
                while accum>=.001:
                    try:
                        k=b.tick
                        if k%10==0:b.send_position_targets(lib.sample(k*.001),k*.001,k//10)
                        b.step()
                    except (RuntimeError,AssertionError) as e:state.update(fault=str(e),paused=True);break
                    accum-=.001
                    if args.pause_at and not inspection_paused and b.tick>=round(args.pause_at*1000):
                        state['paused']=True;inspection_paused=True;accum=0;break
                    if b.tick>=19000:state['paused']=True;accum=0;break
            width,height=glfw.get_framebuffer_size(win)
            if width and height:
                if not b.extra:
                    b.data.ctrl[:]=0;mujoco.mj_forward(b.model,b.data);b.observe()
                e=b.extra;phase=lib.phase(e['t']);pw=max(360,int(width*.44));vw=width-pw;bottom=65
                camera.lookat[:]=b.data.xpos[b.base]+[0,0,-.03]
                view=mujoco.MjrRect(0,bottom,vw,height-bottom-72)
                mujoco.mjv_updateScene(b.model,b.data,opt,None,camera,mujoco.mjtCatBit.mjCAT_ALL,scene);mujoco.mjr_render(view,scene,ctx)
                box(0,height-72,width,72,(.025,.035,.05,1));box(vw,bottom,pw,height-bottom-72,(.035,.055,.07,1));box(0,0,width,bottom,(.02,.03,.04,1))
                title=f"{label} | V0_1-R4_1 | {phase['stage']} | t={e['t']:.3f}s | {'PAUSED' if state['paused'] else 'RUNNING'}\n100Hz reference / 1kHz LIVE physics | SIM_ONLY | {config_label}\n{state['fault']}"
                text(10,height-5,width-20,68,title)
                contact=' '.join(n+(' ON' if f>=5 else ' off') for n,f in zip(('FL','FR','RL','RR'),e['fz']))
                prep=f"{phase['local']:.2f}/0.50s" if e['t']>=3 and phase['prep'] else 'inactive'
                lines=['Support J2 extra: 0.00 deg',f'PREPARE: {prep} (time hold)', 'No active load pre-transfer',contact,'16 axes: TARGET / ACTUAL degrees']
                for l,n in enumerate(('FL','FR','RL','RR')):
                    q=e['q'][4*l:4*l+4]*DEG;r=e['ref'][4*l:4*l+4]*DEG
                    lines.append(f'{n} J1 {r[0]:+5.1f}/{q[0]:+5.1f}  J2 {r[1]:+5.1f}/{q[1]:+5.1f}')
                    lines.append(f'   J3 {r[2]:+5.1f}/{q[2]:+5.1f}  J4 {r[3]:+5.1f}/{q[3]:+5.1f}')
                lines.append('CAD plate / contact proxy tilt deg')
                for l,n in enumerate(('FL','FR','RL','RR')):lines.append(f"{n}: {e['cad_plate_tilt'][l]*DEG:5.2f} / {e['proxy_tilt'][l]*DEG:5.2f}")
                lines += [f"Roll/Pitch {e['rpy'][0]*DEG:+.2f}/{e['rpy'][1]*DEG:+.2f}",f'Internal contact peak {b.internal_force_peak:.1f} N',f"J3 ground min {min(e['j3_ground'])*1000:.1f} mm"]
                pitch=min(23.,(height-350)/len(lines))
                for i,line in enumerate(lines):text(vw+8,height-82-i*pitch,pw-14,pitch,line)
                text(vw+12,238,pw-20,25,'ACTUAL Fz / N (>=5N loaded)')
                scale=max(90,float(e['fz'].max())*1.1);bw=(pw-24)/4
                for l,n in enumerate(('FL','FR','RL','RR')):
                    xx=vw+12+l*bw;box(xx+7,100,bw-14,95,(.12,.14,.16,1));box(xx+7,100,bw-14,95*e['fz'][l]/scale,(.1,.7,.85,1))
                    text(xx+5,222,bw-8,22,f"{e['fz'][l]:.1f}");text(xx+12,96,bw-10,25,n)
                text(10,height-100,vw-15,25,'Mouse orbit/zoom | F6 pause | F5 reset')
                if b.tick>=19000:text(10,110,vw-15,35,'HOME + 2 cycles complete. Reset to restart.')
                for i,label2 in enumerate(('Continue' if state['paused'] else 'Pause','Reset')):
                    xx=8+i*(width-16)/2;box(xx,12,(width-16)/2-4,40,(.08,.22,.28,1));text(xx+8,49,(width-16)/2-15,35,label2)
                glfw.swap_buffers(win)
                if now>=status_at:
                    write(ROOT/f'runtime/gui_{args.model}_{os.getpid()}.json',dict(state,time_s=e['t'],phase=phase,source='LIVE_mj_step_not_replay',mj_step_calls=b.tick,
                        base_xyz=b.data.qpos[:3].tolist(),reference_deg=(e['ref']*DEG).tolist(),actual_deg=(e['q']*DEG).tolist(),Fz_N=e['fz'].tolist(),
                        CAD_plate_tilt_deg=(e['cad_plate_tilt']*DEG).tolist(),proxy_tilt_deg=(e['proxy_tilt']*DEG).tolist(),
                        camera=dict(azimuth=float(camera.azimuth),elevation=float(camera.elevation),distance=float(camera.distance)),configuration=config_label));status_at=now+1
            time.sleep(max(0,1/60-(time.monotonic()-now)))
    finally:ctx.free();glfw.destroy_window(win);glfw.terminate()

if __name__=='__main__':main()
