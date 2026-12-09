"""Registra a missao original durante a travessia: percurso humano continuo, sem atalhos por paredes."""
from pathlib import Path
import numpy as np
from PIL import Image,ImageDraw,ImageFont
from coppeliasim_zmqremoteapi_client import RemoteAPIClient
HERE=Path(__file__).resolve().parent
c=RemoteAPIClient(port=23020); s=c.require('sim'); s.loadScene(str(HERE/'BioDump_clinica.ttt'))
cam=s.getObject('/Camera_documentacao'); person=s.getObject('/Pessoa'); robot=s.getObject('/BioDump')
pos=[4,-5,7]; target=[.5,.35,0]
z=np.array(target)-pos; z/=np.linalg.norm(z); x=np.cross([0,0,1],z); x/=np.linalg.norm(x); y=np.cross(z,x)
s.setObjectMatrix(cam,-1,np.column_stack([x,y,z,pos]).flatten().tolist())
s.setStepping(True); s.startSimulation(); frames=[]
font=ImageFont.truetype('C:/Windows/Fonts/arial.ttf',18)
for i in range(1600):
 s.step(); t=s.getSimulationTime()
 if t<29 or i%8: continue
 s.handleVisionSensor(cam); data,res=s.getVisionSensorImg(cam)
 im=Image.frombytes('RGB',tuple(res),data).transpose(Image.Transpose.FLIP_TOP_BOTTOM).resize((960,720))
 d=ImageDraw.Draw(im); d.rectangle((0,0,960,66),fill='#12394b')
 d.text((18,10),'Pessoa = circulacao na clinica; o BioDump aguarda sua passagem.',font=font,fill='white')
 stage='Saida do laboratorio pela porta' if t<35 else 'Travessia do corredor' if t<61 else 'Entrada pela porta da Sala 102'
 d.text((18,37),f'{t:.1f} s | {stage} | gravacao acelerada 4x',font=font,fill='#98e6dc')
 frames.append(im)
frames[0].save(HERE.parent/'documentacao'/'pessoa_sem_atravessar_paredes.gif',save_all=True,append_images=frames[1:],duration=100,loop=0)
s.stopSimulation(); s.setStepping(False); print('Travessia gravada sem alterar a cena original.')
