"""Gera cena no CoppeliaSim 4.10. Use instância vazia, porta 23010 por padrão.
pip install coppeliasim-zmqremoteapi-client trimesh numpy
python criar_cena.py --port 23010
Nunca substitui uma cena que já contenha BioDump sem --rebuild.
"""
from pathlib import Path
import argparse,json,math
import numpy as np
import trimesh as tm
from coppeliasim_zmqremoteapi_client import RemoteAPIClient
HERE=Path(__file__).resolve().parent
ap=argparse.ArgumentParser(); ap.add_argument('--port',type=int,default=23020); ap.add_argument('--rebuild',action='store_true'); ap.add_argument('--instancia-dedicada',action='store_true'); args=ap.parse_args()
if not args.instancia_dedicada: raise SystemExit('Use --instancia-dedicada somente em instancia separada: o gerador fecha a cena atual.')
c=RemoteAPIClient(port=args.port); sim=c.require('sim')
if sim.getSimulationState()!=sim.simulation_stopped: raise RuntimeError('Pare a simulacao primeiro.')
# This generator is intended for a dedicated empty simulator instance.
existing=sim.getObject('/BioDump',{'noError':True})
if existing!=-1 and not args.rebuild: raise RuntimeError('BioDump ja existe; use --rebuild em instancia dedicada.')
sim.closeScene()
default_floor=sim.getObject('/Floor',{'noError':True})
if default_floor!=-1: sim.removeObjects(sim.getObjectsInTree(default_floor,sim.handle_all,0))
WHITE=[.82,.88,.9]; DARK=[.12,.18,.22]; BLUE=[.03,.44,.62]
obstacles=[]
def alias(h,n): sim.setObjectAlias(h,n); return h
def primitive(n,size,pos,col=WHITE,typ=None,parent=None,respond=True):
    h=alias(sim.createPrimitiveShape(typ or sim.primitiveshape_cuboid,size,0),n)
    sim.setObjectPosition(h,-1,pos); sim.setShapeColor(h,None,sim.colorcomponent_ambient_diffuse,col)
    sim.setObjectInt32Param(h,sim.shapeintparam_static,1); sim.setObjectInt32Param(h,sim.shapeintparam_respondable,int(respond))
    if parent is not None: sim.setObjectParent(h,parent,True)
    return h
def wall(n,x1,x2,y1,y2,height=1.0,col=WHITE):
    obstacles.append([x1,x2,y1,y2]); return primitive(n,[x2-x1,y2-y1,height],[(x1+x2)/2,(y1+y2)/2,height/2],col)
primitive('Piso',[8,6,.08],[0,0,-.04],[.72,.78,.8])
for x in [-4,4]: wall('Parede_externa',x-.05,x+.05,-3,3,.8)
for y in [-3,3]: wall('Parede_externa',-4,4,y-.05,y+.05,.8)
# Upper consultation rooms and lower service rooms; door gaps 0.9m.
for lo,hi in [(-4,-2.95),(-2.05,-.45),(.45,2.05),(2.95,4)]: wall('Parede_salas',lo,hi,.70,.80,.75)
for x in [-1.33,1.33]: wall('Divisoria',x-.04,x+.04,.8,3,.75)
for lo,hi in [(-4,-2.95),(-2.05,2.05),(2.95,4)]: wall('Parede_servicos',lo,hi,-.80,-.70,.75)
wall('Divisoria_servicos',.96,1.04,-3,-.8,.75)
for idx,x in enumerate([-2.5,0,2.5]):
    wall('Bancada_'+str(idx),x-.75,x+.65,2.45,2.90,.7,[.4,.62,.68])
    primitive('Tampo_'+str(idx),[1.5,.55,.04],[x-.05,2.67,.74],[.91,.94,.94])
    primitive('Ponto_coleta_'+str(idx),[.48,.48,.006],[x,1.65,.004],[.23,.64,.64],respond=False)
primitive('Base_carga',[.65,.55,.02],[-2.5,-1.9,.01],BLUE,respond=False)
# Low station: robot stops before the tray and discharges over its left edge.
binbounds=[2.905,3.605,-2.35,-1.65]
primitive('Recipiente_fundo',[.7,.7,.025],[3.255,-2,.0125],[.72,.22,.22])
primitive('Recipiente_entrada',[.012,.7,.06],[2.905,-2,.03],[.72,.22,.22])
primitive('Recipiente_fundo_alto',[.012,.7,.18],[3.605,-2,.09],[.72,.22,.22])
for y in [-2.35,-1.65]: primitive('Recipiente_borda',[.7,.012,.18],[3.255,y,.09],[.72,.22,.22])
root=alias(sim.createDummy(.015),'BioDump')
sim.setModelProperty(root,0)
gate=alias(sim.createJoint(sim.joint_revolute,sim.jointmode_kinematic,0,[.02,.007]),'Alcapao_eixo')
sim.setObjectPosition(gate,-1,[-.084,0,.250]); sim.setObjectOrientation(gate,-1,[-math.pi/2,0,0]); sim.setObjectParent(gate,root,True)
sim.setJointInterval(gate,False,[0,math.radians(35)])
for p in json.loads((HERE.parent/'cad'/'assembly.json').read_text(encoding='utf-8')):
    if p['name'] in ['teste_folga_eixo','tala_universal_carenagem']: continue
    m=tm.load(HERE.parent/'cad'/'STL'/(p['name']+'.stl')); m.apply_transform(p['print_to_assembly']); m.apply_scale(.001)
    center=m.bounds.mean(axis=0); v=m.vertices-center
    h=alias(sim.createShape(0,math.radians(25),v.flatten().tolist(),m.faces.flatten().tolist()),p['name'].replace('+','p').replace('-','m'))
    sim.setObjectPosition(h,-1,center.tolist()); sim.setShapeColor(h,None,sim.colorcomponent_ambient_diffuse,p['color'])
    sim.setObjectInt32Param(h,sim.shapeintparam_static,1)
    sim.setObjectInt32Param(h,sim.shapeintparam_respondable,int(p['name'] in ['alcapao','toboga_frontal']))
    sim.setObjectSpecialProperty(h,sim.objectspecialproperty_renderable)
    sim.setObjectParent(h,gate if p['name']=='alcapao' else root,True)
for i,(x,y) in enumerate([(x,y) for x in [-.100,.100] for y in [-.137,.137]],1):
    j=alias(sim.createJoint(sim.joint_revolute,sim.jointmode_kinematic,0,[.025,.01]),'Roda_eixo_'+str(i)); sim.setObjectPosition(j,-1,[x,y,.045]); sim.setObjectOrientation(j,-1,[math.pi/2,0,0]); sim.setObjectParent(j,root,True)
    h=primitive('Pneu_'+str(i),[.09,.09,.030],[x,y,.045],DARK,sim.primitiveshape_cylinder,respond=False)
    sim.setObjectOrientation(h,-1,[math.pi/2,0,0]); sim.setObjectParent(h,j,True)
    hub=primitive('Calota_'+str(i),[.047,.047,.003],[x,y+(.016 if y>0 else -.016),.045],[.20,.27,.30],sim.primitiveshape_cylinder,respond=False)
    sim.setObjectOrientation(hub,-1,[math.pi/2,0,0]); sim.setObjectParent(hub,j,True)
primitive('Lidar_visual',[.055,.055,.026],[-.169,0,.382],DARK,sim.primitiveshape_cylinder,root,False)
primitive('Janela_acrilico_referencia',[.001,.128,.046],[.156,0,.220],[.07,.19,.25],parent=root,respond=False)
for y in [-.040,0,.040]: primitive('Indicador_frontal',[.003,.008,.005],[.158,y,.184],[.1,.85,.6],parent=root,respond=False)
# Side decal; embedded into the saved scene, no external image dependency at run time.
from PIL import Image,ImageDraw,ImageFont
im=Image.new('RGB',(800,200),(239,245,247)); draw=ImageDraw.Draw(im)
font=ImageFont.truetype('C:/Windows/Fonts/arial.ttf',145); draw.text((35,10),'BioDump',font=font,fill=(0,123,164))
logo=HERE.parent/'documentacao'/'BioDump_decal.png'; im.save(logo)
glb=tm.load(HERE.parent/'cad'/'BioDump_montado.glb',force='scene')
for name in glb.graph.nodes_geometry:
    if not name.startswith('marca_adesivo_'): continue
    transform,geom=glb.graph[name]; mesh=glb.geometry[geom].copy(); mesh.apply_transform(transform)
    center=mesh.bounds.mean(axis=0)
    decal=alias(sim.createShape(0,.4,(mesh.vertices-center).flatten().tolist(),mesh.faces.flatten().tolist()),name)
    sim.setObjectPosition(decal,-1,center.tolist()); sim.setObjectParent(decal,root,True)
    sim.setObjectInt32Param(decal,sim.shapeintparam_static,1); sim.setObjectInt32Param(decal,sim.shapeintparam_respondable,0)
    sim.setObjectSpecialProperty(decal,sim.objectspecialproperty_renderable); sim.setShapeColor(decal,None,sim.colorcomponent_ambient_diffuse,BLUE)
# Commercial electronic reference assemblies; visual only, not electrically simulated.
ecolors=json.loads((HERE.parent/'cad'/'cores_eletronica.json').read_text(encoding='utf-8'))
groups={}
for name in glb.graph.nodes_geometry:
    if name not in ecolors: continue
    gid=name.split('_')[0]
    if gid not in groups:
        groups[gid]=alias(sim.createDummy(.001),gid+'_Eletronica'); sim.setObjectParent(groups[gid],root,True)
        sim.setObjectInt32Param(groups[gid],sim.objintparam_visibility_layer,0)
    transform,geom=glb.graph[name]; mesh=glb.geometry[geom].copy(); mesh.apply_transform(transform)
    center=mesh.bounds.mean(axis=0)
    eh=alias(sim.createShape(0,.5,(mesh.vertices-center).flatten().tolist(),mesh.faces.flatten().tolist()),name)
    sim.setObjectPosition(eh,-1,center.tolist()); sim.setObjectParent(eh,groups[gid],True)
    sim.setObjectInt32Param(eh,sim.shapeintparam_static,1); sim.setObjectInt32Param(eh,sim.shapeintparam_respondable,0)
    sim.setObjectSpecialProperty(eh,sim.objectspecialproperty_renderable)
    sim.setShapeColor(eh,None,sim.colorcomponent_ambient_diffuse,ecolors[name])
# Distributed rays at 0.25m detect low obstacles (not a claimed faithful RPLidar model).
for i in range(24):
    angle=i*2*math.pi/24
    h=alias(sim.createProximitySensor(sim.proximitysensor_ray,16,1,[1,1,1,1,1,1,0,0],[.01,2.5,0,0,0,0,0,0,0,0,0,0,.005,0,0]),'Laser_'+str(i+1))
    sim.setObjectPosition(h,-1,[.18*math.cos(angle),.18*math.sin(angle),.25])
    co,si=math.cos(angle),math.sin(angle)
    sim.setObjectMatrix(h,-1,[-si,0,co,.18*co,co,0,si,.18*si,0,1,0,.25]); sim.setObjectParent(h,root,True)
    sim.setObjectInt32Param(h,sim.objintparam_visibility_layer,0)
person=alias(sim.createDummy(.01),'Pessoa')
primitive('Tronco',[.22,.32,.43],[0,0,1.13],[.08,.52,.60],parent=person,respond=False)
primitive('Quadril',[.20,.29,.16],[0,0,.865],DARK,parent=person,respond=False)
primitive('Cabeca',[.22,.22,.24],[0,0,1.49],[.74,.50,.35],sim.primitiveshape_spheroid,person,False)
for i,sg in enumerate([-1,1],1):
    primitive('Perna_'+str(i),[.115,.115,.77],[0,sg*.09,.43],DARK,sim.primitiveshape_cylinder,person,False)
    primitive('Sapato_'+str(i),[.22,.12,.08],[.035,sg*.09,.045],[.06,.09,.12],parent=person,respond=False)
    primitive('Braco_'+str(i),[.09,.09,.45],[0,sg*.205,1.1],[.08,.52,.60],sim.primitiveshape_cylinder,person,False)
    primitive('Mao_'+str(i),[.09,.08,.12],[0,sg*.205,.82],[.74,.50,.35],sim.primitiveshape_spheroid,person,False)
sim.setObjectPosition(person,-1,[0,1.35,0])
sim.setObjectPosition(root,-1,[-2.5,-1.9,0])
config={'obstacles':obstacles,'base':[-2.5,-1.9,0],'dock':[2.79,-2,0],'bin':binbounds,'jobs':[{'name':'Sala 101','goal':[-2.5,1.65,math.pi/2]},{'name':'Laboratorio','goal':[0,1.65,math.pi/2]},{'name':'Sala 102','goal':[2.5,1.65,math.pi/2]}]}
sim.writeCustomDataBlock(sim.handle_scene,'BioDump_config',sim.packTable(config))
script=sim.createScript(sim.scripttype_simulation,(HERE/'controlador.lua').read_text(encoding='utf-8'),0,'lua'); alias(script,'Controlador_BioDump')
sim.setObjectParent(script,root,True)
sim.setFloatParam(sim.floatparam_simulation_time_step,.05)
# Overview sensor for reproducible screenshots and a useful default GUI view.
cam=sim.getObject('/DefaultCamera',{'noError':True})
def lookat(pos,target):
    z=np.array(target)-np.array(pos); z=z/np.linalg.norm(z); x=np.cross([0,0,1],z); x=x/np.linalg.norm(x); y=np.cross(z,x)
    M=np.column_stack([x,y,z,pos]); return M.flatten().tolist()
if cam!=-1: sim.setObjectMatrix(cam,-1,lookat([8,-10,10],[0,0,0]))
vision=alias(sim.createVisionSensor(1+2,[1280,960,0,0],[.05,40,math.radians(58),.01,0,0,.88,.92,.95,0,0]),'Camera_documentacao')
sim.setObjectMatrix(vision,-1,lookat([7,-9,10],[0,0,0]))
sim.saveScene(str(HERE/'BioDump_clinica.ttt'))
(HERE/'ambiente.json').write_text(json.dumps(config,indent=2),encoding='utf-8')
print('Cena salva:',HERE/'BioDump_clinica.ttt',flush=True)
