import numpy as np
from model import inverse,forward,steering
from plotting import panels, plt

t = np.linspace(0,10,1001)
points = [np.array([60,0,85])-np.array([10,5,0])*np.cos(ti*np.pi/5) for ti in t]
q = np.array([inverse(p) for p in points])
print('Peak FK error, cm',max(np.linalg.norm(forward(a)-p) for a,p in zip(q,points)))
axes = panels('Three-axis reach  /  Crossing the base plane y = 0', ['Angle (rad)','Rate (rad/s)'])
for i in range(3):
    axes[0].plot(t,q[:,i],label=f'Axis {i+1}')
    axes[1].plot(t,np.gradient(q[:,i],t,edge_order=2))
axes[0].legend()
plt.savefig('assets/result.png',dpi=150)
d = np.geomspace(.006,2,500)
fig,ax = plt.subplots(figsize=(8,3),layout='constrained')
ax.loglog(d,.7/d+.4,label='Original law')
ax.loglog(d,[steering(x,1) for x in d],label='Limited')
ax.set(xlabel='Front range (m)',ylabel='Yaw command (rad/s)',title='Synthetic sweep  /  Left range fixed at 1 m')
ax.legend()
plt.savefig('assets/sonar.png',dpi=150)

from estimator import step

rng = np.random.default_rng(42)
x,p = np.zeros(3),np.eye(3)*.1
t = np.arange(1,1001)*.02
truth = np.column_stack((np.sin(t),1-np.cos(t)))
path = []
for ti in t:
    measurement = None if 6<ti<8 else ti+rng.normal(0,np.sqrt(.002))
    x,p = step(x,p,1.02,1.01,.02,measurement)
    path.append(x[:2])
error = np.linalg.norm(np.array(path)-truth,axis=1)
print('Synthetic position RMSE (m)',np.mean(error**2)**.5)
axes = panels('Yaw updates  /  Biased circular odometry', ['Position error (m)','Heading source'])
axes[0].plot(t,error)
axes[1].step(t,((t<=6)|(t>=8)).astype(int))
axes[1].set_yticks([0,1],['Prediction','IMU'])
plt.savefig('assets/estimation.png',dpi=150)
