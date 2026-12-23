import os, time, pathlib, tempfile, subprocess, shutil, datetime, json
from pymavlink import mavutil as mu
P=pathlib.Path
root=P.cwd()
base=P(tempfile.mkdtemp(dir=P.home()))
print(base)
assert not (set(x[1] for x in __import__('socket').if_nameindex()) - {'lo'})
links=[];procs=[];stats={};start=time.monotonic()
try:
 for i in (1,2):
  d=base/str(i)
  (d/'collmot').mkdir(parents=True)
  shutil.copyfile(root/'modules/libskybrush/test/fixtures/forward_left_back.skyb', d/'collmot/show.skyb')
  lat=-35.363261+0.000135*(i-1)
  (d/'show.parm').write_text(f'SHOW_ORIGIN_LAT {round(lat*1e7)}\nSHOW_ORIGIN_LNG 1491652300\nSHOW_ORIENTATION 0\nSHOW_SYNC_MODE 1\nSHOW_START_AUTH 0\nSHOW_START_TIME -1\n')
  procs.append(subprocess.Popen([root/'build/sitl/bin/arducopter','--model','+','--speedup','1','--defaults',str(root/'Tools/autotest/default_params/copter.parm')+',show.parm','--sysid',str(i),'-I'+str(20+i),'--home',f'{lat},149.16523,584,0'],cwd=d,stdout=(d/'output').open('w'),stderr=subprocess.STDOUT))
 time.sleep(3)
 for i in (1,2):
  c=mu.mavlink_connection(f'tcp:127.0.0.1:{5760+(20+i)*10}',retries=12)
  links.append(c)
 for i,c in enumerate(links,1):
  c.wait_heartbeat(timeout=6)
  assert c.target_system==i
  stats[i]=dict(stage=-1,peak=0,armed=False)
  c.mav.request_data_stream_send(i,1,0,10,1)
  c.mav.rc_channels_override_send(i,1,1500,1500,1000,1500,0,0,0,0)
  c.set_mode(127)
 scheduled=False
 while (now:=time.monotonic()-start)<190:
  for i,c in enumerate(links,1):
   s=stats[i]
   for _ in range(60):
    m=c.recv_match()
    if m is None:break
    k=m.get_type()
    if k=='SYSTEM_TIME':s['utc']=m.time_unix_usec/1e6
    if k=='STATUSTEXT' and m.severity<=5:print(i,m.text)
    if k=='HEARTBEAT':
     s['mode']=m.custom_mode;s['armed']=bool(m.base_mode&128)
    if k=='GLOBAL_POSITION_INT':
     s['peak']=max(s['peak'],m.relative_alt)
     if m.relative_alt>500 and 'lift' not in s:s['lift']=time.monotonic()-start
    if k=='DATA16' and m.type==91:
     stage=m.data[7]&15
     if stage!=s['stage']:
      s['stage']=stage;s[str(stage)]=time.monotonic()-start;print(i,round(now,3),stage,s.get('utc'))
  if not scheduled and now>46 and all(s.get('utc',0)>1e9 for s in stats.values()):
   tow=(int(max(s['utc'] for s in stats.values()))-315964800+18+18)%604800
   print('schedule',tow,stats)
   for i,c in enumerate(links,1):
    c.set_mode(127)
    c.mav.param_set_send(i,1,b'SHOW_START_TIME',tow,mu.mavlink.MAV_PARAM_TYPE_REAL32)
    c.mav.param_set_send(i,1,b'SHOW_START_AUTH',1,mu.mavlink.MAV_PARAM_TYPE_REAL32)
   scheduled=True
  if all(s['stage']==8 and not s['armed'] for s in stats.values()):break
  time.sleep(.005)
 print(json.dumps(stats,indent=2))
 assert all(s['stage']==8 and not s['armed'] and s['peak']>8000 for s in stats.values())
 for key in ['3','lift','4','7','8']:print('delta',key,abs(stats[1][key]-stats[2][key]))
finally:
 for p in procs:
  p.terminate();p.wait(timeout=10)

