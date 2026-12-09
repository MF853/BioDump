"""Ensaio isolado do mecanismo no CoppeliaSim; gera GIF de evidencia, sem alterar o .ttt."""
from pathlib import Path
import math,numpy as np
from PIL import Image,ImageDraw
from coppeliasim_zmqremoteapi_client import RemoteAPIClient
HERE=Path(__file__).resolve().parent
c=RemoteAPIClient(port=23020); s=c.require('sim')
s.loadScene(str(HERE/'BioDump_clinica.ttt'))
r=s.getObject('/BioDump'); cfg=s.unpackTable(s.readCustomDataBlock(s.handle_scene,'BioDump_config'))
cfg['jobs']=[{'name':'Ensaio do mecanismo','goal':[2.79,-2,0]}]; cfg['base']=[2.79,-2,0]
s.writeCustomDataBlock(s.handle_scene,'BioDump_config',s.packTable(cfg)); s.setObjectPosition(r,-1,[2.79,-2,0])
cam=s.getObject('/Camera_documentacao')
pos=[3.60,-2.95,.75]; target=[2.98,-2,.20]
z=np.array(target)-pos; z/=np.linalg.norm(z); x=np.cross([0,0,1],z); x/=np.linalg.norm(x); y=np.cross(z,x)
s.setObjectMatrix(cam,-1,np.column_stack([x,y,z,pos]).flatten().tolist())
s.setStepping(True); s.startSimulation(); frames=[]
for i in range(210):
 s.step()
 if i%2: continue
 s.handleVisionSensor(cam); data,res=s.getVisionSensorImg(cam)
 im=Image.frombytes('RGB',tuple(res),data).transpose(Image.Transpose.FLIP_TOP_BOTTOM).resize((800,600))
 d=ImageDraw.Draw(im); d.rectangle((0,0,800,54),fill='#12394b')
 state=s.getStringSignal('BioDump_estado'); state=state.decode() if isinstance(state,bytes) else state
 d.text((16,12),'BioDump v2 | alcapao interno e descarga FRONTAL',fill='white')
 d.text((16,32),f'{s.getSimulationTime():.1f}s | {state}',fill='#98e6dc')
 frames.append(im)
frames[0].save(HERE.parent/'documentacao'/'descarte_Coppelia.gif',save_all=True,append_images=frames[1:],duration=100,loop=0)
frames[65].save(HERE.parent/'documentacao'/'Coppelia_mecanismo.png')
s.stopSimulation(); s.setStepping(False)
print('GIF salvo; cenario reduzido de ensaio, cena original preservada.')
