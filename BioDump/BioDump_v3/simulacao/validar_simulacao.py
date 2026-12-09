"""Executa a cena carregada em uma instancia dedicada na porta 23010 e registra evidencias."""
from pathlib import Path
import json, csv, argparse,time
from PIL import Image
from coppeliasim_zmqremoteapi_client import RemoteAPIClient
HERE=Path(__file__).resolve().parent; DOC=HERE.parent/'documentacao'
ap=argparse.ArgumentParser(); ap.add_argument('--port',type=int,default=23020); args=ap.parse_args()
c=RemoteAPIClient(port=args.port); sim=c.require('sim')
if sim.getSimulationState()!=sim.simulation_stopped: sim.stopSimulation()
sim.loadScene(str(HERE/'BioDump_clinica.ttt'))
sim.setStepping(True)
camera=sim.getObject('/Camera_documentacao')
def capture(name):
    sim.handleVisionSensor(camera); data,res=sim.getVisionSensorImg(camera)
    Image.frombytes('RGB',tuple(res),data).transpose(Image.Transpose.FLIP_TOP_BOTTOM).save(DOC/name)
capture('Coppelia_clinica.png')
sim.startSimulation(); rows=[]; previous=''; result=None; images=set(); bagtrace=[]
for i in range(12000):
    sim.step()
    if i%5: continue
    state=sim.getStringSignal('BioDump_estado')
    if isinstance(state,bytes): state=state.decode()
    raw=sim.getStringSignal('BioDump_telemetria')
    if raw:
        row=json.loads(raw)
        if not rows or row['time']>rows[-1]['time']: rows.append(row)
    if state and (state in ['ABRINDO_ALCAPAO','DESCARTANDO'] or state.startswith('ERRO')):
        h=sim.getObject('/Residuo_ficticio_1',{'noError':True})
        if h!=-1: bagtrace.append([sim.getSimulationTime(),*sim.getObjectPosition(h,-1)])
    if state!=previous:
        print(round(sim.getSimulationTime(),1),state,flush=True); previous=state
        if state and ('DESCARTANDO' in state or 'AGUARDANDO_CARGA' in state) and state not in images:
            images.add(state); capture('Coppelia_etapa_'+str(len(images))+'.png')
    if state=='CONCLUIDO': result=json.loads(sim.getStringSignal('BioDump_resultado')); break
    if state and state.startswith('ERRO'): break
max_human_speed=0
for a,b in zip(rows,rows[1:]):
    speed=((a['human_x']-b['human_x'])**2+(a['human_y']-b['human_y'])**2)**.5/(b['time']-a['time'])
    max_human_speed=max(max_human_speed,speed)
passed=previous=='CONCLUIDO' and result['completed']==3 and result['person_wall_violations']==0 and result['person_finished'] and result['stops']>0 and max_human_speed<.46
report={'coppelia_version':sim.getInt32Param(sim.intparam_program_version),'simulation_time_s':sim.getSimulationTime(),'last_state':previous,'passed':passed,'max_observed_human_speed_m_s':max_human_speed,'result':result}
(DOC/'validacao_simulacao.json').write_text(json.dumps(report,indent=2,ensure_ascii=False),encoding='utf-8')
(DOC/'trajetoria_residuo.json').write_text(json.dumps(bagtrace),encoding='utf-8')
with (DOC/'trajetoria.csv').open('w',newline='',encoding='utf-8-sig') as f:
    w=csv.DictWriter(f,fieldnames=['time','x','y','state','completed','stops','human_x','human_y']); w.writeheader(); w.writerows(rows)
print(json.dumps(report,ensure_ascii=False),flush=True)
sim.stopSimulation(); sim.setStepping(False)
