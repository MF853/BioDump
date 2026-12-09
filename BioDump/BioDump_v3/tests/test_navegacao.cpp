// g++ -std=c++17 -O2 -I firmware/BioDumpESP32 tests/test_navegacao.cpp -o /tmp/test_nav && /tmp/test_nav
// Robô simulado num cômodo: gera varreduras por ray casting e roda o mesmo laço do firmware
// (varredura -> ICP -> seguir -> motores), conferindo se o centro do robô chega ao alvo.
#include <assert.h>
#include <stdio.h>
#include "lidar.h"
#include "navegacao.h"

struct Seg { float ax, ay, bx, by; };
struct Ret { float x0, y0, x1, y1; };
static Seg comodo[24];
static Ret caixas[6];
static int nSeg = 0, nCaixas = 0;
static void caixa(float x0, float y0, float x1, float y1) {
  caixas[nCaixas++] = {x0, y0, x1, y1};
  comodo[nSeg++] = {x0, y0, x1, y0};
  comodo[nSeg++] = {x1, y0, x1, y1};
  comodo[nSeg++] = {x1, y1, x0, y1};
  comodo[nSeg++] = {x0, y1, x0, y0};
}

const float LIDAR_ATE_CENTRO = 170;
const Robo ROBO = {LIDAR_ATE_CENTRO, 320, 152 + 50, 700, 600, 150, 200, 170};

// A carcaça (300 x 304 mm em volta do centro) encosta em algum obstáculo interno?
static bool colidiu(float X, float Y, float T) {
  float c = cosf(T), s = sinf(T);
  for (int k = 1; k < nCaixas; k++) {  // caixas[0] são as paredes
    const Ret& b = caixas[k];
    for (int i = 0; i < 4; i++) {
      float al = i & 1 ? 150 : -150, la = i & 2 ? 152 : -152;
      float qx = X + c * al - s * la, qy = Y + s * al + c * la;  // canto do robô
      if (qx > b.x0 && qx < b.x1 && qy > b.y0 && qy < b.y1) return true;
      float bx = i & 1 ? b.x1 : b.x0, by = i & 2 ? b.y1 : b.y0;  // canto da caixa
      float a2 = c * (bx - X) + s * (by - Y), l2 = -s * (bx - X) + c * (by - Y);
      if (fabsf(a2) < 150 && fabsf(l2) < 152) return true;
    }
  }
  return false;
}

// Varredura vista do LiDAR do robô com centro em (X, Y) e rumo T (mundo).
static void varrer(float X, float Y, float T, uint16_t* s, unsigned& ruido) {
  float ox = X - cosf(T) * LIDAR_ATE_CENTRO, oy = Y - sinf(T) * LIDAR_ATE_CENTRO;
  for (int i = 0; i < VARREDURA; i++) {
    float a = T + i * float(M_PI) / 180, dx = cosf(a), dy = sinf(a), t = 1e9;
    for (int k = 0; k < nSeg; k++) {
      const Seg& g = comodo[k];
      float ex = g.bx - g.ax, ey = g.by - g.ay, den = dx * ey - dy * ex;
      if (fabsf(den) < 1e-9f) continue;
      float wx = g.ax - ox, wy = g.ay - oy;
      float tt = (wx * ey - wy * ex) / den, u = (wx * dy - wy * dx) / den;
      if (tt > 0 && u >= 0 && u <= 1 && tt < t) t = tt;
    }
    ruido = ruido * 1103515245 + 12345;
    bool falha = (ruido >> 16) % 20 == 0;  // 5% sem retorno
    s[i] = t > 12000 || falha ? 0 : uint16_t(t + int((ruido >> 8) % 21) - 10);  // ±10 mm
  }
}

// Leva o robô do centro (0,0,0) ao ponto (wx, wy) do mundo. Retorna o erro final (mm).
static float missao(float wx, float wy) {
  static uint16_t s[VARREDURA];
  static Icp icp;
  unsigned ruido = 1;
  float X = 0, Y = 0, T = 0;
  varrer(X, Y, T, s, ruido);
  icp.referencia(s);
  // Referência = LiDAR no início, em (-170, 0) com rumo 0.
  float gx = wx + LIDAR_ATE_CENTRO, gy = wy;
  Pose pose, anterior;
  int lado = 1, parado = 0;
  for (int passo = 0; passo < 1200; passo++) {
    assert(!colidiu(X, Y, T));
    varrer(X, Y, T, s, ruido);
    Pose p;  // chute: velocidade constante, como no firmware
    p.x = 2 * pose.x - anterior.x, p.y = 2 * pose.y - anterior.y;
    p.th = pose.th + normalizar(pose.th - anterior.th);
    float q = icp.alinhar(s, p);
    assert(q > 0.5f);
    anterior = pose, pose = p;
    // Pose real do LiDAR no referencial da referência.
    float lx = X - cosf(T) * LIDAR_ATE_CENTRO + LIDAR_ATE_CENTRO, ly = Y - sinf(T) * LIDAR_ATE_CENTRO;
    assert(hypotf(pose.x - lx, pose.y - ly) < 60 && fabsf(normalizar(pose.th - T)) < 0.05f);
    Comando c = seguir(pose, gx, gy, s, ROBO, lado);
    assert(!c.semSaida);
    if (c.chegou) return hypotf(X - wx, Y - wy);
    // Parada de segurança do firmware: andando para a frente com algo a 420 mm da rampa.
    bool bloqueado = false;
    for (int i = 0; i < VARREDURA; i++)
      bloqueado |= c.esq > 0 && c.dir > 0 && s[i] && noCorredor(i, s[i], 0, 320, 420, 152 + 50) >= 0;
    parado = bloqueado ? parado + 1 : 0;
    assert(parado < 100);  // o firmware desiste após 10 s bloqueado
    if (bloqueado) continue;
    // Cinemática diferencial, 100 ms por volta do LiDAR, 30% de escorregamento no giro.
    float v = (c.esq + c.dir) / 2.0f * 1.5f, w = (c.dir - c.esq) * 1.5f / 250 * 0.7f;
    X += v * cosf(T) * 0.1f, Y += v * sinf(T) * 0.1f, T += w * 0.1f;
  }
  assert(!"não chegou");
  return 1e9;
}

int main() {
  // Cômodo 4 x 3 m com um armário e um pilar (quebram a simetria).
  caixa(-1500, -1500, 2500, 1500);
  caixa(1200, 600, 1600, 1000);
  caixa(-800, -1200, -600, -1000);
  caixa(700, -600, 1100, -200);  // bem no meio do caminho até o primeiro alvo

  Pose p0;
  int lado = 1;
  static uint16_t vazio[VARREDURA], parede[VARREDURA];
  assert(seguir(p0, 1170, 0, vazio, ROBO, lado).esq == 200);  // alvo à frente: anda reto
  Comando e = seguir(p0, 170, 1000, vazio, ROBO, lado);       // alvo à esquerda: gira à esquerda
  assert(e.esq < 0 && e.dir > 0 && !e.chegou);
  assert(seguir(p0, 200, 30, vazio, ROBO, lado).chegou);     // já está no alvo
  // Obstáculo a 600 mm, bem à frente: o rumo escolhido desvia e o lado fica memorizado.
  for (int i = -8; i <= 8; i++) parede[(i + VARREDURA) % VARREDURA] = 600;
  float r = rumoLivre(parede, 0, 150 + 700, ROBO, lado);
  assert(!isnan(r) && fabsf(r) > 0.3f && lado == (r > 0 ? 1 : -1));
  // Cercado por todos os lados: sem saída.
  for (auto& mm : parede) mm = 400;
  assert(seguir(p0, 3000, 0, parede, ROBO, lado).semSaida);

  float erroFrente = missao(1800, -800);   // à frente e à direita, contornando a caixa
  float erroAtras = missao(-900, 900);     // atrás e à esquerda: gira ~135° antes
  printf("erro final: %.0f mm e %.0f mm\n", erroFrente, erroAtras);
  assert(erroFrente < 200 && erroAtras < 200);
  puts("ok");
}
