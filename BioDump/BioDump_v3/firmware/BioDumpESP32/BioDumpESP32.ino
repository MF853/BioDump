// BioDump — ESP32 DevKit + L298N (4 motores, 2 por lado) + MG995 (alçapão) + D500 LiDAR.
// Celular (Wi-Fi): mapa ao vivo do LiDAR, controle manual, "ir até o ponto" e descarte.
// Sem encoders: a posição durante a navegação vem do próprio LiDAR (ICP, ver navegacao.h).
#include <WiFi.h>
#include <WebServer.h>
#include <ESP32Servo.h>
#include <esp_system.h>
#include "lidar.h"
#include "navegacao.h"

const char* SSID = "BioDump";

// ---- Pinos -----------------------------------------------------------------
const int IN1 = 27, IN2 = 26;  // lado esquerdo  (mesma pinagem do ProjetoRobotica)
const int IN3 = 25, IN4 = 33;  // lado direito
const int SERVO_PINO = 32;     // sinal do MG995 via resistor de 1 kΩ
const int LIDAR_RX = 13;       // Tx do LiDAR -> GPIO13 (UART2). Só RX: o D500 não recebe comandos.

// ---- Calibração (ajuste na bancada) ------------------------------------------
const int VELOCIDADE = 200;       // 0-255 em frente/ré (PWM nos pinos IN, jumpers ENA/ENB no lugar)
const int VELOCIDADE_GIRO = 170;  // 0-255 no giro sobre o próprio eixo
const unsigned long TIMEOUT_MS = 500;  // para se o celular parar de mandar comandos

// Alçapão: cabo no carretel. Soltar cabo abre (gravidade), recolher fecha.
// Ache os dois ângulos com o comando serial "a <graus>" ANTES de amarrar o cabo.
const int ALCAPAO_FECHADO = 90, ALCAPAO_ABERTO = 20;
const float SERVO_GRAUS_POR_S = 60;          // rampa: evita pico de corrente do MG995
const unsigned long ESPERA_DESCARTE_MS = 3000;  // alçapão aberto aguardando a carga descer

// LiDAR (mm, a partir do centro do sensor). Calibre olhando o mapa no celular:
// objeto à frente do robô tem de aparecer para cima (LIDAR_FRENTE_GRAUS; o log
// "[LIDAR] mais próximo" ajuda) e objeto à esquerda, à esquerda (senão inverta LIDAR_HORARIO).
const float LIDAR_FRENTE_GRAUS = 0;
const bool LIDAR_HORARIO = true;     // o LD19 conta os ângulos no sentido horário
const float LIDAR_ATE_FRENTE = 320;  // centro do LiDAR até a ponta da rampa
const float LIDAR_ATE_CENTRO = 170;  // centro do LiDAR até o meio entre os eixos (centro do giro)
const float LARGURA_ROBO = 304;
const float MEIA_LARGURA = LARGURA_ROBO / 2 + 50;  // corredor de obstáculo: robô + folga
const float PARA_EM = 420, RETOMA_EM = 600;  // histerese (valores da simulação)
const bool EXIGIR_LIDAR = true;      // false só para testar a tração sem o LiDAR ligado

// Navegação "ir até o ponto": mais lenta que o manual para o ICP acompanhar o movimento.
const int VEL_NAV = 170, GIRO_NAV = 160;
const float TOLERANCIA_ALVO = 150;          // mm
const float CASAMENTO_MIN = 0.35;           // fração mínima de pontos casados pelo ICP
const float ALCANCE_DESVIO = 700;           // caminho livre exigido à frente da rampa (mm)
const unsigned long DESISTE_BLOQUEIO_MS = 10000;  // parado diante de obstáculo, sem rumo livre
const unsigned long DESISTE_NAV_MS = 90000;       // tempo máximo de uma ida até o ponto

WebServer server(80);
Servo servo;
ESP32PWM pwm[4];
Ld19 lidar;
Icp icp;
const Robo ROBO = {LIDAR_ATE_CENTRO, LIDAR_ATE_FRENTE, MEIA_LARGURA, ALCANCE_DESVIO,
                   RETOMA_EM, TOLERANCIA_ALVO, VEL_NAV, GIRO_NAV};

char comando = 'S';
unsigned long ultimoCmd = 0, ultimoPacote = 0, ultimoObstaculo = 0;
float obstaculoMm = -1;
float servoPos = ALCAPAO_FECHADO;
int servoAlvo = ALCAPAO_FECHADO;
int descarte = 0;  // 0 parado, 1 abrindo, 2 aguardando carga, 3 fechando
unsigned long inicioEspera = 0;

uint16_t montando[VARREDURA], varredura[VARREDURA];  // volta em curso / última volta completa
float grausAnterior = 0;
bool novaVarredura = false;

enum { NAV_NADA, NAV_INDO, NAV_CHEGOU, NAV_PERDIDO, NAV_BLOQUEADO };
const char* NAV_NOMES[] = {"cancelada", "indo", "chegou", "perdeu a localização", "sem caminho livre"};
int nav = NAV_NADA, perdas = 0, ladoDesvio = 1;
uint32_t navId = 0;
float alvoX = 0, alvoY = 0, casamento = 0;
Pose pose, poseAnterior;
Comando navCmd = {0, 0, false, false};
unsigned long inicioNav = 0, ultimaPose = 0, bloqueadoDesde = 0, tempoIcpUs = 0;

// Diagnóstico de 1 s no monitor serial.
uint32_t pacotes = 0;
float maisProximoMm = 1e9, maisProximoGraus = 0;

bool lidarOk() { return ultimoPacote && millis() - ultimoPacote < 500; }
// ponytail: um único ponto no corredor já para o robô por 250 ms; filtrar por contagem se houver paradas falsas.
bool obstaculo() { return millis() - ultimoObstaculo < 250; }
bool frenteBloqueada() { return obstaculo() || (EXIGIR_LIDAR && !lidarOk()); }

// PWM com sinal por lado, -255 a 255. Lado girando ao contrário: inverta os fios dele no L298N.
void mover(int esq, int dir) {
  esq = constrain(esq, -255, 255);
  dir = constrain(dir, -255, 255);
  static int ultEsq = 9, ultDir = 9;  // loga só quando muda o sentido de algum lado
  int se = (esq > 0) - (esq < 0), sd = (dir > 0) - (dir < 0);
  if (se != ultEsq || sd != ultDir) Serial.printf("[MOTOR] esquerda=%d direita=%d\n", esq, dir);
  ultEsq = se;
  ultDir = sd;
  pwm[0].write(esq > 0 ? esq : 0);
  pwm[1].write(esq < 0 ? -esq : 0);
  pwm[2].write(dir > 0 ? dir : 0);
  pwm[3].write(dir < 0 ? -dir : 0);
}

void terminarNavegacao(int resultado) {
  if (nav == NAV_INDO) Serial.printf("[NAV] %s\n", NAV_NOMES[resultado]);
  nav = resultado;
}

void navegar() {
  // Pose velha (ICP falhando): espera parado em vez de seguir às cegas.
  if (nav != NAV_INDO || millis() - ultimaPose > 400) return mover(0, 0);
  if ((navCmd.esq > 0 && navCmd.dir > 0 && frenteBloqueada()) || navCmd.semSaida) {
    if (!bloqueadoDesde) bloqueadoDesde = millis();
    if (millis() - bloqueadoDesde > DESISTE_BLOQUEIO_MS) terminarNavegacao(NAV_BLOQUEADO);
    return mover(0, 0);
  }
  bloqueadoDesde = 0;
  mover(navCmd.esq, navCmd.dir);
}

// Reaplicado a cada volta do loop: um obstáculo que aparece com o robô andando o para na hora,
// e ele segue sozinho quando o caminho libera (como na simulação).
void aplicarComando() {
  if (descarte) return mover(0, 0);
  switch (comando) {
    case 'F': frenteBloqueada() ? mover(0, 0) : mover(VELOCIDADE, VELOCIDADE); break;
    case 'B': mover(-VELOCIDADE, -VELOCIDADE); break;
    case 'L': mover(-VELOCIDADE_GIRO, VELOCIDADE_GIRO); break;
    case 'R': mover(VELOCIDADE_GIRO, -VELOCIDADE_GIRO); break;
    case 'N': navegar(); break;
    default: mover(0, 0);
  }
}

void lerLidar() {
  while (Serial2.available()) {
    if (!lidar.feed(Serial2.read())) continue;
    ultimoPacote = millis();
    pacotes++;
    for (int i = 0; i < Ld19::PONTOS; i++) {
      float mm = lidar.distancia(i), graus = lidar.angulo(i);
      if (graus < grausAnterior - 180) {  // passou por 0°: fecha a volta
        memcpy(varredura, montando, sizeof varredura);
        memset(montando, 0, sizeof montando);
        novaVarredura = true;
      }
      grausAnterior = graus;
      if (mm == 0) continue;  // sem retorno
      if (mm < maisProximoMm) maisProximoMm = mm, maisProximoGraus = graus;
      float d = noCorredor(graus, mm, LIDAR_FRENTE_GRAUS, LIDAR_ATE_FRENTE,
                           obstaculo() ? RETOMA_EM : PARA_EM, MEIA_LARGURA);
      if (d >= 0) ultimoObstaculo = millis(), obstaculoMm = d;
      if (mm < 100) continue;  // mastro e cabos do próprio sensor
      int b = lroundf((LIDAR_HORARIO ? -1 : 1) * (graus - LIDAR_FRENTE_GRAUS));
      montando[(b % VARREDURA + VARREDURA) % VARREDURA] = mm;
    }
  }
}

// A cada volta completa do LiDAR, durante a navegação: ICP -> pose -> próximo comando.
void atualizarNavegacao() {
  if (nav == NAV_INDO && millis() - ultimaPose > 2000) terminarNavegacao(NAV_PERDIDO);
  if (nav == NAV_INDO && millis() - inicioNav > DESISTE_NAV_MS) terminarNavegacao(NAV_BLOQUEADO);
  if (!novaVarredura) return;
  novaVarredura = false;
  if (nav != NAV_INDO) return;
  Pose p;  // chute: mesma velocidade da volta anterior
  p.x = 2 * pose.x - poseAnterior.x;
  p.y = 2 * pose.y - poseAnterior.y;
  p.th = pose.th + normalizar(pose.th - poseAnterior.th);
  unsigned long t0 = micros();
  casamento = icp.alinhar(varredura, p);
  tempoIcpUs = micros() - t0;
  if (casamento < CASAMENTO_MIN) {
    if (++perdas >= 5) terminarNavegacao(NAV_PERDIDO);
    return;
  }
  perdas = 0;
  poseAnterior = pose;
  pose = p;
  ultimaPose = millis();
  navCmd = seguir(pose, alvoX, alvoY, varredura, ROBO, ladoDesvio);  // desvia do que vê agora
  if (navCmd.chegou) terminarNavegacao(NAV_CHEGOU);
}

void atualizarAlcapao() {
  static unsigned long t = 0;
  if (millis() - t < 20) return;
  t = millis();
  float passo = SERVO_GRAUS_POR_S * 0.02f;
  servoPos = fabsf(servoAlvo - servoPos) <= passo ? servoAlvo : servoPos + (servoAlvo > servoPos ? passo : -passo);
  servo.write(lroundf(servoPos));

  if (descarte == 1 && servoPos == ALCAPAO_ABERTO) descarte = 2, inicioEspera = millis();
  if (descarte == 2 && millis() - inicioEspera > ESPERA_DESCARTE_MS) descarte = 3, servoAlvo = ALCAPAO_FECHADO;
  if (descarte == 3 && servoPos == ALCAPAO_FECHADO) descarte = 0, Serial.println("[ALCAPAO] descarte concluído");
}

void iniciarDescarte() {
  if (descarte) return;
  if (nav == NAV_INDO) terminarNavegacao(NAV_NADA);
  comando = 'S';
  descarte = 1;
  servoAlvo = ALCAPAO_ABERTO;
  Serial.println("[ALCAPAO] descarte iniciado");
}

// Bancada sem Wi-Fi: "a <graus>" move o servo, "d" faz um descarte completo.
void lerSerial() {
  static String linha;
  while (Serial.available()) {
    char c = Serial.read();
    if (c != '\n' && c != '\r') {
      if (linha.length() < 16) linha += c;
      continue;
    }
    linha.trim();
    if (linha.startsWith("a ") && !descarte) {
      servoAlvo = constrain(linha.substring(2).toInt(), 0, 180);
      Serial.printf("[ALCAPAO] alvo %d°\n", servoAlvo);
    } else if (linha == "d") {
      iniciarDescarte();
    } else if (linha.length()) {
      Serial.println("[SERIAL] Use: a <graus> (ex.: a 90) | d (descarte)");
    }
    linha = "";
  }
}

void diagnostico() {
  static unsigned long t = 0;
  if (millis() - t < 1000) return;
  t = millis();
  int pontos = 0;
  for (uint16_t mm : varredura) pontos += mm != 0;
  Serial.printf("[LIDAR] %s %.1f Hz, %u pacotes/s, erros CRC %u, %d°/360 com retorno, "
                "mais próximo %.0f mm a %.1f°, frente %s\n",
                lidarOk() ? "ok" : "SEM DADOS", lidar.grausPorSegundo() / 360.0, pacotes, lidar.errosCrc,
                pontos, maisProximoMm, maisProximoGraus, frenteBloqueada() ? "BLOQUEADA" : "livre");
  if (nav == NAV_INDO)
    Serial.printf("[NAV] pose x=%.0f y=%.0f %.1f°, casamento %.0f%%, ICP %lu ms\n", pose.x, pose.y,
                  pose.th * 180 / M_PI, casamento * 100, tempoIcpUs / 1000);
  pacotes = 0;
  maisProximoMm = 1e9;
}

const char PAGINA[] = R"html(<!doctype html><html lang="pt-BR"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1"><title>BioDump</title><style>
body{margin:0;font:16px system-ui,sans-serif;background:#f3f5f4;color:#1d2b2a;text-align:center}
main{max-width:460px;margin:auto;padding:16px}#estado{min-height:3em}.alerta{color:#a33b26;font-weight:700}
canvas{width:100%;background:#fff;border:1px solid #cfd8d5;border-radius:14px;touch-action:manipulation}
.linha{display:flex;gap:10px;align-items:center;margin-top:10px}select{font:inherit;min-height:44px}
#cruz{display:grid;grid-template-columns:repeat(3,1fr);gap:10px;margin:16px 0}
button{font:inherit;font-size:24px;min-height:64px;border:1px solid #cfd8d5;border-radius:14px;background:#fff;touch-action:manipulation}
button.on{background:#1b6b5a;color:#fff}#ir{flex:1;font-size:18px;background:#1b6b5a;color:#fff;border:0}
#descartar{width:100%;font-size:18px;background:#a33b26;color:#fff;border:0}
button:disabled{opacity:.5}button:focus-visible,select:focus-visible{outline:3px solid #c48a1c;outline-offset:3px}
</style></head><body><main><h1>BioDump</h1>
<p id="estado" role="status" aria-live="polite">Conectando…</p>
<canvas id="mapa" width="600" height="600" role="img" aria-label="Mapa do LiDAR: robô no centro, frente para cima. Toque para escolher um ponto."></canvas>
<div class="linha"><label>Escala <select id="raio"><option value="2000">2 m</option><option value="4000" selected>4 m</option><option value="8000">8 m</option></select></label>
<button id="ir" disabled>Ir até o ponto</button></div>
<div id="cruz" role="group" aria-label="Direção">
<span></span><button data-d="F" aria-label="Frente" aria-pressed="false">↑</button><span></span>
<button data-d="L" aria-label="Girar à esquerda" aria-pressed="false">←</button><button data-d="S" aria-label="Parar">■</button><button data-d="R" aria-label="Girar à direita" aria-pressed="false">→</button>
<span></span><button data-d="B" aria-label="Ré" aria-pressed="false">↓</button><span></span></div>
<button id="descartar">Descartar carga</button>
<p><small>O robô contorna obstáculos simples; escolha pontos a uns 60 cm de paredes e móveis. Toque numa direção para mover; toque de novo ou em ■ para parar. Qualquer botão cancela a ida até o ponto. Sem sinal por 0,5 s, o robô para.</small></p>
</main><script>
let atual='S',alvo=null,navId=null,ultimo=null;
const $=id=>document.getElementById(id),bs=document.querySelectorAll('[data-d]');
const est=$('estado'),desc=$('descartar'),ir=$('ir'),cv=$('mapa'),g=cv.getContext('2d');
const fases=['','Abrindo alçapão…','Aguardando a carga descer…','Fechando alçapão…'];
const fim=['','','Chegou ao ponto.','Parou: perdeu a localização (o mapa mudou demais).','Parou: não encontrou caminho livre até o ponto.'];
const marcar=()=>bs.forEach(x=>{const on=x.dataset.d==atual&&atual!='S';x.classList.toggle('on',on);if(x.dataset.d!='S')x.setAttribute('aria-pressed',on)});
const escala=()=>cv.width/2/$('raio').value;
const tela=(x,y,s)=>[cv.width/2-y*s,cv.height/2-x*s];  // x frente (para cima), y esquerda
const indo=e=>e.nav==1&&e.id===navId;
// Alvo no referencial atual do LiDAR: durante a navegação ele está no referencial do início.
const alvoAtual=e=>{
  if(!alvo||!indo(e))return alvo;
  const [x,y,t]=e.p,dx=alvo.x-x,dy=alvo.y-y;
  return {x:Math.cos(t)*dx+Math.sin(t)*dy,y:-Math.sin(t)*dx+Math.cos(t)*dy};
};
function desenha(e){
  const s=escala(),W=cv.width,H=cv.height;
  g.clearRect(0,0,W,H);g.strokeStyle='#e3e9e6';
  for(let r=1000;r<=+$('raio').value;r+=1000){g.beginPath();g.arc(W/2,H/2,r*s,0,7);g.stroke()}
  g.fillStyle='#1b6b5a';
  e.d.forEach((mm,i)=>{if(!mm)return;const a=i*Math.PI/180,[u,v]=tela(mm*Math.cos(a),mm*Math.sin(a),s);g.fillRect(u-2,v-2,4,4)});
  const [u0,v0]=tela(e.f,e.w/2,s),[u1,v1]=tela(2*e.c-e.f,-e.w/2,s);
  g.fillStyle='#1d2b2a40';g.fillRect(u0,v0,u1-u0,v1-v0);
  g.fillStyle='#1d2b2a';g.beginPath();g.arc(W/2,H/2,5,0,7);g.fill();
  const a=alvoAtual(e);
  if(a){const [u,v]=tela(a.x,a.y,s);g.strokeStyle='#a33b26';g.lineWidth=4;g.beginPath();g.arc(u,v,12,0,7);g.stroke();g.lineWidth=1}
}
const mostra=e=>{
  if(atual=='N'&&navId!==null&&e.id===navId&&e.nav!=1){atual='S';alvo=null;marcar()}  // navId fica: mostra o resultado
  ultimo=e;desenha(e);
  let t;
  if(e.desc)t=fases[e.desc];
  else if(indo(e))t=atual=='N'?(e.obst?'Obstáculo à frente: procurando caminho…':'Indo até o ponto…'):'Navegação pausada: toque ■ para cancelar.';
  else if(e.nav>1&&e.id===navId)t=fim[e.nav];
  else if(!e.lidar)t='LiDAR sem dados: frente bloqueada';
  else if(e.obst)t=`Obstáculo à frente (${e.mm} mm)`;
  else t=alvo?'Ponto escolhido: toque em “Ir até o ponto”.':'Toque no mapa para escolher um ponto.';
  est.textContent=t;est.className=e.desc||e.obst||!e.lidar||e.nav>2?'alerta':'';
  desc.disabled=e.desc>0;ir.disabled=!alvo||atual=='N'||e.desc>0||!e.lidar;
};
const send=(c='')=>fetch('/cmd?'+c+'d='+atual).then(r=>r.json()).then(mostra).catch(()=>{est.textContent='Sem conexão com o robô';est.className='alerta'});
const cancelar=()=>{if(atual=='N'){alvo=null;navId=null}};
bs.forEach(b=>b.onclick=()=>{cancelar();atual=atual==b.dataset.d?'S':b.dataset.d;marcar();send('c=1&')});
desc.onclick=()=>{cancelar();atual='S';marcar();fetch('/descarte',{method:'POST'}).then(()=>send())};
cv.onclick=ev=>{
  if(atual=='N')return;
  const r=cv.getBoundingClientRect(),s=escala(),u=(ev.clientX-r.left)*cv.width/r.width,v=(ev.clientY-r.top)*cv.height/r.height;
  alvo={x:Math.round((cv.height/2-v)/s),y:Math.round((cv.width/2-u)/s)};
  if(ultimo)mostra(ultimo);
};
ir.onclick=()=>{
  atual='N';navId=null;marcar();ir.disabled=true;
  fetch(`/alvo?x=${alvo.x}&y=${alvo.y}`,{method:'POST'})
    .then(r=>r.ok?r.json():r.text().then(t=>{throw Error(t)}))
    .then(j=>{navId=j.id})
    .catch(err=>{atual='S';est.textContent='Não foi possível iniciar: '+err.message;est.className='alerta'});
};
$('raio').onchange=()=>ultimo&&desenha(ultimo);
setInterval(send,200);
</script></body></html>)html";

// Heartbeat da página (a cada 200 ms) e cliques nos botões (c=1). Responde estado + última volta.
void handleCmd() {
  char d = server.arg("d").charAt(0);
  if (!d || !strchr("FBLRSN", d)) d = 'S';
  // Só um clique cancela a navegação: um heartbeat "S" atrasado apenas pausa o robô.
  if (server.hasArg("c")) {
    if (nav == NAV_INDO) terminarNavegacao(NAV_NADA);
    nav = NAV_NADA;  // também apaga a mensagem da navegação anterior
  }
  comando = d;
  ultimoCmd = millis();
  static char json[3000];
  int n = snprintf(json, sizeof json,
                   "{\"lidar\":%d,\"obst\":%d,\"mm\":%.0f,\"desc\":%d,\"nav\":%d,\"id\":%u,"
                   "\"p\":[%.0f,%.0f,%.4f],\"f\":%.0f,\"c\":%.0f,\"w\":%.0f,\"d\":[",
                   lidarOk(), obstaculo(), obstaculoMm, descarte, nav, navId, pose.x, pose.y, pose.th,
                   LIDAR_ATE_FRENTE, LIDAR_ATE_CENTRO, LARGURA_ROBO);
  for (int i = 0; i < VARREDURA; i++) n += snprintf(json + n, sizeof json - n, i ? ",%u" : "%u", varredura[i]);
  snprintf(json + n, sizeof json - n, "]}");
  server.send(200, "application/json", json);
}

// Alvo em mm no referencial do LiDAR no momento do toque (x frente, y esquerda).
void handleAlvo() {
  String sx = server.arg("x"), sy = server.arg("y");
  char *fx, *fy;
  float x = strtof(sx.c_str(), &fx), y = strtof(sy.c_str(), &fy);
  if (sx.isEmpty() || sy.isEmpty() || *fx || *fy || !(fabsf(x) <= 12000) || !(fabsf(y) <= 12000))
    return server.send(400, "text/plain; charset=utf-8", "Use /alvo?x=<mm>&y=<mm> (até 12 m).");
  if (descarte || !lidarOk())
    return server.send(409, "text/plain; charset=utf-8", "LiDAR sem dados ou descarte em andamento.");
  icp.referencia(varredura);
  pose = poseAnterior = Pose();
  alvoX = x, alvoY = y;
  navCmd = {0, 0, false, false};
  perdas = 0, ladoDesvio = 1, bloqueadoDesde = 0, inicioNav = ultimaPose = millis(), casamento = 1;
  nav = NAV_INDO;
  navId++;
  Serial.printf("[NAV] #%u alvo x=%.0f y=%.0f mm\n", navId, x, y);
  server.send(200, "application/json", "{\"id\":" + String(navId) + "}");
}

void setup() {
  Serial.begin(115200);
  esp_reset_reason_t motivo = esp_reset_reason();
  Serial.printf("\n[BOOT] BioDump. Motivo do reset: %d%s\n", motivo,
                motivo == ESP_RST_BROWNOUT ? " (BROWNOUT: confira a alimentação de servo/motores)" : "");

  const int pinos[4] = {IN1, IN2, IN3, IN4};
  for (int i = 0; i < 4; i++) pwm[i].attachPin(pinos[i], 1000, 8);
  mover(0, 0);

  servo.setPeriodHertz(50);
  servo.attach(SERVO_PINO, 500, 2400);
  servo.write(ALCAPAO_FECHADO);

  Serial2.setRxBufferSize(4096);  // folga enquanto o servidor web ou o ICP ocupam o loop
  Serial2.begin(230400, SERIAL_8N1, LIDAR_RX, -1);

  WiFi.mode(WIFI_AP);
  char senha[33];
  snprintf(senha, sizeof(senha), "%08lx%08lx%08lx%08lx",
           (unsigned long)esp_random(), (unsigned long)esp_random(),
           (unsigned long)esp_random(), (unsigned long)esp_random());
  WiFi.softAP(SSID, senha);
  Serial.printf("[WIFI] Senha desta sessão: %s\n", senha);
  Serial.printf("[WIFI] Conecte em %s e abra http://%s\n", SSID, WiFi.softAPIP().toString().c_str());
  server.on("/", [] { server.send(200, "text/html", PAGINA); });
  server.on("/cmd", handleCmd);
  server.on("/alvo", HTTP_POST, handleAlvo);
  server.on("/descarte", HTTP_POST, [] { iniciarDescarte(); server.send(204); });
  server.begin();
}

void loop() {
  lerLidar();
  server.handleClient();
  lerSerial();
  if (ultimoCmd && millis() - ultimoCmd > TIMEOUT_MS) {
    Serial.println("[MOTOR] Sem comandos do celular: parando (timeout)");
    comando = 'S';
    ultimoCmd = 0;
  }
  atualizarNavegacao();
  aplicarComando();
  atualizarAlcapao();
  diagnostico();
}
