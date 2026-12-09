-- BioDump: A* em mapa conhecido + cinemática diferencial ideal + descarte dinâmico.
-- A pose vem do simulador. Não implementa SLAM, MQTT ou deformação de sacos.
sim=require('sim')
function wrap(a) return math.atan2(math.sin(a),math.cos(a)) end
function setState(s)
    state=s; entered=sim.getSimulationTime()
    sim.setStringSignal('BioDump_estado',s)
    sim.addLog(sim.verbosity_scriptinfos,'BioDump | '..s)
    events[#events+1]={time=entered,state=s}
    if ui then simUI.setLabelText(ui,1,s) end
end
function blocked(x,y)
    if x < -3.65 or x > 3.65 or y < -2.65 or y > 2.65 then return true end
    for _,r in ipairs(cfg.obstacles) do
        if x>r[1]-.29 and x<r[2]+.29 and y>r[3]-.29 and y<r[4]+.29 then return true end
    end
    return false
end
function plan(goal)
    local p=sim.getObjectPosition(root,-1)
    local step=.1
    local function key(x,y) return x..':'..y end
    local sx,sy=math.floor(p[1]/step+.5),math.floor(p[2]/step+.5)
    local gx,gy=math.floor(goal[1]/step+.5),math.floor(goal[2]/step+.5)
    local open={{sx,sy,0,0}}; local best={[key(sx,sy)]=0}; local prev={}; local found=nil
    while #open>0 do
        local bi=1
        for i=2,#open do if open[i][4]<open[bi][4] then bi=i end end
        local n=table.remove(open,bi); local k=key(n[1],n[2])
        if n[1]==gx and n[2]==gy then found=k; break end
        for _,d in ipairs({{1,0},{-1,0},{0,1},{0,-1},{1,1},{1,-1},{-1,1},{-1,-1}}) do
            local x,y=n[1]+d[1],n[2]+d[2]; local nk=key(x,y)
            local cost=n[3]+math.sqrt(d[1]^2+d[2]^2)
            if not blocked(x*step,y*step) and not blocked(n[1]*step,y*step) and not blocked(x*step,n[2]*step) and (not best[nk] or cost<best[nk]) then
                best[nk]=cost; prev[nk]={k,x,y}
                open[#open+1]={x,y,cost,cost+math.sqrt((gx-x)^2+(gy-y)^2)}
            end
        end
    end
    if not found then setState('ERRO: sem caminho livre'); path={}; return end
    local rev={}; local k=found
    while prev[k] do local e=prev[k]; rev[#rev+1]={e[2]*step,e[3]*step}; k=e[1] end
    path={}; for i=#rev,1,-1 do path[#path+1]=rev[i] end
    path[#path+1]={goal[1],goal[2]}; waypoint=1; finalYaw=goal[3]
    sim.addDrawingObjectItem(route,nil)
    local last=p
    for _,pt in ipairs(path) do sim.addDrawingObjectItem(route,{last[1],last[2],.015,pt[1],pt[2],.015}); last=pt end
end
function nextJob()
    if #queue>0 then
        current=table.remove(queue,1); plan(current.goal); setState('INDO_COLETAR: '..current.name)
    else plan(cfg.base); setState('RETORNANDO_BASE') end
end
function scan()
    local nearest=10
    personDistance=10
    sim.addDrawingObjectItem(laserLines,nil)
    for _,h in ipairs(lasers) do
        local hit,dist,pt,obj=sim.handleProximitySensor(h)
        if hit>0 then
            local pos=sim.getObjectPosition(h,-1)
            local m=sim.getObjectMatrix(h,-1); local q=sim.multiplyVector(m,pt)
            sim.addDrawingObjectItem(laserLines,{pos[1],pos[2],pos[3],q[1],q[2],q[3]})
            nearest=math.min(nearest,dist)
            if personShapes[obj] then personDistance=math.min(personDistance,dist) end
        end
    end
    return nearest
end
function drive(dt)
    local p=sim.getObjectPosition(root,-1); local yaw=sim.getObjectOrientation(root,-1)[3]
    local target=path[waypoint]
    if not target then
        local err=wrap(finalYaw-yaw)
        if math.abs(err)<.025 then return true end
        sim.setObjectOrientation(root,-1,{0,0,yaw+math.max(-.8,math.min(.8,err*2))*dt}); return false
    end
    local dx,dy=target[1]-p[1],target[2]-p[2]; local dist=math.sqrt(dx*dx+dy*dy)
    if dist<.035 then waypoint=waypoint+1; return false end
    local err=wrap(math.atan2(dy,dx)-yaw)
    local w=math.max(-.9,math.min(.9,err*3))
    local v=math.min(.23,dist*2)*math.max(0,math.cos(err))
    if math.abs(err)>.4 then v=0 end
    -- An external moving person is detected by actual proximity rays at chassis height.
    if personDistance<.42 or (stopped and personDistance<.60) then
        if not stopped then stops=stops+1; stopped=true; events[#events+1]={time=sim.getSimulationTime(),state='PARADA_OBSTACULO'} end
        if not personStopTime then personStopTime=sim.getSimulationTime() end
        v=0; w=0
    else stopped=false end
    if nearest<.10 then v=0; w=0 end
    local nx,ny=p[1]+v*math.cos(yaw)*dt,p[2]+v*math.sin(yaw)*dt
    if blocked(nx,ny) then setState('ERRO: margem de colisao'); return false end
    sim.setObjectPosition(root,-1,{nx,ny,0}); sim.setObjectOrientation(root,-1,{0,0,yaw+w*dt})
    distance=distance+math.abs(v)*dt
    for i,h in ipairs(wheels) do
        local sign=(i%2==0) and 1 or -1
        sim.setJointPosition(h,sim.getJointPosition(h)+(v+sign*w*.137)/.045*dt)
    end
    return false
end
function toggleEletronica()
    if not capas then
        capas={}
        for _,h in ipairs(sim.getObjectsInTree(root,sim.object_shape_type,0)) do
            local n=sim.getObjectAlias(h,0)
            if n:find('carenagem') or n:find('cuba') or n:find('moldura') or n:find('Janela') or n:find('marca_') or n=='alcapao' then
                capas[h]=sim.getObjectInt32Param(h,sim.objintparam_visibility_layer)
            end
        end
    end
    eletronicaAberta=not eletronicaAberta
    for h,mask in pairs(capas) do sim.setObjectInt32Param(h,sim.objintparam_visibility_layer,eletronicaAberta and 0 or mask) end
end
function sysCall_init()
    cfg=sim.unpackTable(sim.readCustomDataBlock(sim.handle_scene,'BioDump_config'))
    root=sim.getObject('/BioDump'); gate=sim.getObject('/BioDump/Alcapao_eixo')
    personHandle=sim.getObject('/Pessoa'); personShapes={}; wheels={}; lasers={}
    for _,h in ipairs(sim.getObjectsInTree(personHandle,sim.object_shape_type,0)) do personShapes[h]=true end
    personLegs={sim.getObject('/Pessoa/Perna_1'),sim.getObject('/Pessoa/Perna_2')}
    personStarted=nil; personStopTime=nil; personIndex=1; personStage='AGUARDANDO'; personWallViolations=0; personMinClearance=100; personTravel=0
    personWaypoints={{0,1.35},{0,.95},{0,.45},{0,0},{.8,0},{1.5,0},{2.5,0},{2.5,.45},{2.5,.95},{2.5,1.35},{3.5,1.35}}
    for i=1,4 do wheels[i]=sim.getObject('/BioDump/Roda_eixo_'..i) end
    for i=1,24 do lasers[i]=sim.getObject('/BioDump/Laser_'..i) end
    queue=cfg.jobs; events={}; completed=0; distance=0; stops=0; nearest=10; personDistance=10
    route=sim.addDrawingObject(sim.drawing_lines,3,0,-1,5000,{.1,.65,.9})
    laserLines=sim.addDrawingObject(sim.drawing_lines,1,0,-1,100,{.25,.85,.7})
    if not sim.getBoolParam(sim.boolparam_headless) then pcall(function()
        simUI=require('simUI')
        ui=simUI.create('<ui title="BioDump v3 | UPE" closeable="false" placement="topLeft"><label id="1" text="Iniciando"/><button text="Ver / ocultar interior eletronico" on-click="toggleEletronica"/><label text="Eletronica: volumes comerciais de referencia"/><label text="Pessoa: circulacao na clinica / teste de parada"/><label id="2" text="Pessoa aguardando"/><label text="Carga nas salas: deposito humano representado por espera de 3 s"/><label text="Mapa conhecido + A* | pose ideal | carga rigida"/></ui>')
    end) end
    nextJob()
end
function movePerson(dt,t)
    if not personStarted then return end
    local target=personWaypoints[personIndex]
    if not target then personStage='CHEGOU_A_SALA'; return end
    if personIndex==5 and (not personStopTime or t-personStopTime<2) then personStage='TRAVESSIA: ROBO DEVE AGUARDAR'; return end
    local p=sim.getObjectPosition(personHandle,-1)
    local dx,dy=target[1]-p[1],target[2]-p[2]; local d=math.sqrt(dx*dx+dy*dy)
    if d<.005 then personIndex=personIndex+1; return end
    local step=math.min(.45*dt,d); local nx,ny=p[1]+dx/d*step,p[2]+dy/d*step
    for _,r in ipairs(cfg.obstacles) do
        local ex=math.max(r[1]-nx,0,nx-r[2]); local ey=math.max(r[3]-ny,0,ny-r[4])
        local clearance=math.sqrt(ex*ex+ey*ey)-.28
        personMinClearance=math.min(personMinClearance,clearance)
        if clearance<0 then personWallViolations=personWallViolations+1; personStage='ERRO: percurso humano bloqueado'; return end
    end
    sim.setObjectPosition(personHandle,-1,{nx,ny,0}); sim.setObjectOrientation(personHandle,-1,{0,0,math.atan2(dy,dx)})
    personTravel=personTravel+step; personStage='CAMINHANDO PELAS PORTAS'
    for i,h in ipairs(personLegs) do sim.setObjectOrientation(h,personHandle,{0,.16*math.sin(personTravel*14+(i-1)*math.pi),0}) end
end
function sysCall_actuation()
    local t=sim.getSimulationTime(); local dt=sim.getSimulationTimeStep()
    -- Continuous trajectory through the lab door and the right room door; no teleports.
    local p=sim.getObjectPosition(root,-1)
    if not personStarted and state:find('INDO_EXPURGO') then
        personStarted=t
    end
    movePerson(dt,t)
    if ui then simUI.setLabelText(ui,2,personStage) end
    if state:find('^INDO_') or state=='RETORNANDO_BASE' then
        if drive(dt) then
            if state:find('INDO_COLETAR') then setState('AGUARDANDO_CARGA: '..current.name)
            elseif state=='RETORNANDO_BASE' then
                setState('CONCLUIDO')
                local es={}; for _,e in ipairs(events) do es[#es+1]=string.format('{"time":%.3f,"state":"%s"}',e.time,e.state) end
                sim.setStringSignal('BioDump_resultado',string.format('{"completed":%d,"distance":%.4f,"stops":%d,"person_wall_violations":%d,"person_min_clearance_m":%.4f,"person_travel_m":%.4f,"person_finished":%s,"events":[%s]}',completed,distance,stops,personWallViolations,personMinClearance,personTravel,tostring(personIndex>#personWaypoints),table.concat(es,',')))
            else
                sim.resetDynamicObject(root+sim.handleflag_model)
                setState('CONFERINDO_ACOPLAMENTO')
            end
        end
    elseif state:find('AGUARDANDO_CARGA') and t-entered>3 then
        bag=sim.createPrimitiveShape(sim.primitiveshape_spheroid,{.055,.055,.055},0)
        sim.setObjectAlias(bag,'Residuo_ficticio_'..(completed+1)); sim.setShapeColor(bag,nil,sim.colorcomponent_ambient_diffuse,{.85,.1,.14})
        sim.setObjectInt32Param(bag,sim.shapeintparam_static,1); sim.setObjectInt32Param(bag,sim.shapeintparam_respondable,1)
        sim.setShapeMass(bag,.04); sim.setObjectParent(bag,root,true); sim.setObjectPosition(bag,root,{-.02,0,.282})
        plan(cfg.dock); setState('INDO_EXPURGO')
    elseif state=='CONFERINDO_ACOPLAMENTO' and t-entered>1.5 then
        setState('ABRINDO_ALCAPAO')
    elseif state=='ABRINDO_ALCAPAO' then
        if not released then
            sim.setObjectParent(bag,-1,true); sim.setObjectInt32Param(bag,sim.shapeintparam_static,0); sim.resetDynamicObject(bag); released=true
        end
        sim.setJointPosition(gate,math.min(math.rad(35),(t-entered)*math.rad(25)))
        if t-entered>2 then setState('DESCARTANDO') end
    elseif state=='DESCARTANDO' then
        local b=sim.getObjectPosition(bag,-1)
        if b[1]>cfg.bin[1] and b[1]<cfg.bin[2] and b[2]>cfg.bin[3] and b[2]<cfg.bin[4] and b[3]<.09 then
            completed=completed+1; setState('FECHANDO_ALCAPAO')
        elseif t-entered>15 then setState('ERRO: residuo nao chegou ao recipiente') end
    elseif state=='FECHANDO_ALCAPAO' then
        sim.setJointPosition(gate,math.max(0,math.rad(35)-(t-entered)*math.rad(25)))
        if t-entered>2 then released=false; nextJob() end
    end
end
function sysCall_sensing()
    nearest=scan()
    local t=sim.getSimulationTime()
    if not lastTrace or t-lastTrace>.5 then
        lastTrace=t
        local p=sim.getObjectPosition(root,-1)
        local hp=sim.getObjectPosition(personHandle,-1)
        sim.setStringSignal('BioDump_telemetria',string.format('{"time":%.3f,"x":%.5f,"y":%.5f,"state":"%s","completed":%d,"stops":%d,"human_x":%.5f,"human_y":%.5f}',t,p[1],p[2],state,completed,stops,hp[1],hp[2]))
    end
end
function sysCall_cleanup() if ui then pcall(simUI.destroy,ui) end end
