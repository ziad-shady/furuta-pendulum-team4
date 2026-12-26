from pathlib import Path
import numpy as np
import json
folder=Path(__file__).resolve().parent
sim={'M':json.loads((folder/'report_metrics.json').read_text())}
from math import sin,cos,pi,atan2,radians,degrees,copysign
def clip(x,b):return min(b,max(-b,x))
def run(key):
 dt=.002;k=12*60/(2*pi*255);km=12*60/(2*pi*250);ra=5.8466
 m=.10220;bc=m*.12455*.062185;H=m*9.80665*.062185;J=.00380687;j=.000763398
 def ode(x):
  a,w,theta,v=x;s=sin(a);c=cos(a);b=-bc*c;M=J+j*s*s
  r=H*s+j*s*c*v*v-.0002*w
  u=km/ra*volts-bc*s*w*w-2*j*s*c*v*w-(.00314728+km*km/ra)*v
  det=M*j-b*b
  return np.array((w,(M*r-b*u)/det,v,(j*u-b*r)/det))
 x=np.array([radians(15),0.,0.,0.])
 K=sim['M']['linear']['K_pp' if key=='PP' else 'K_hil']
 prev_a=x[0];prev_t=fp=fa=pp=pa=rate6=blend=hold=trim=adj=integ=filt=prior=0
 rows=[]
 for i in range(1951):
  a=round(x[0]*1800/(2*pi))*2*pi/1800;t=round(x[2]*1500/(2*pi))*2*pi/1500
  fp+=dt/.07*((a-prev_a)/dt-fp);fa+=dt/.07*((t-prev_t)/dt-fa)
  pr=35/6*fp+pp;pp=-34/6*fp+5/6*pr
  ar=35/6*fa+pa;pa=-34/6*fa+5/6*ar
  rate6+=(a-prev_a-dt*rate6)/.006;prev_a=a;prev_t=t
  e=abs(degrees(a))
  if i>=250:blend=min(1,max(0,(15-e)/7),blend+.005)
  if i>=750:hold=min(blend,max(0,(12-e)/5),hold+.004)
  if i>=1250:trim=min(hold,max(0,(10-e)/4),trim+.004)
  if i>=1500:adj=min(trim,adj+.002)
  ft=trim*min(1,max(0,(abs(pr)-1)/2));local=min(1,max(0,(450-abs(degrees(t)))/250))
  z=[a,(1-.30*blend-.1*hold-.08*ft)*(.5*adj*clip(rate6-pr,1.5)+pr),(1-.2*blend-.05*hold)*t*(.2*adj*local+1),(1-.05*blend-.05*ft)*ar*(1-.04*adj)]
  if key=='PID':
   if i<2:integ=filt=0
   der=(-.15*a-filt)*35
   raw=-2.5*a+integ+der;u=clip(raw,.45)
   if (raw-u)*(-a)<=0:integ-=dt*10*a
   filt+=dt*der
  else:u=-np.dot(K,z)
  goal=clip((u/k*14.095+k*fa)*255/12,195)
  pwm=0 if abs(u)<1e-4 or (goal*prior<=0 and prior!=0) or goal==0 else prior+clip(goal-prior,50)
  prior=pwm;volts=copysign(max(0,abs(pwm)-40),pwm)*12/255
  rows.append([i*.002,degrees(a),degrees(t),pwm*12/255])
  if e>=34:break
  for _ in range(4):
   h=.0005
   k1=ode(x);k2=ode(x+h/2*k1);k3=ode(x+h/2*k2);k4=ode(x+h*k3)
   x+=h/6*(k1+2*k2+2*k3+k4)
 return dict(zip(['t','pend_deg','arm_deg','u_v'],np.array(rows).T))
if __name__=='__main__':
 for k in ['PID','PP','LQR']:
  v=run(k)
  print(k, 'RMS tilt (deg)',np.mean(v['pend_deg']**2)**.5,'peak arm (deg)',np.max(np.abs(v['arm_deg'])))
  np.savetxt(folder/('estimate_'+k+'.csv'),np.column_stack(list(v.values())),delimiter=',',comments='',header=','.join(v.keys()),fmt='%.8g')
