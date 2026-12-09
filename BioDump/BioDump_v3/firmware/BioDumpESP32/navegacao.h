#pragma once
// Localização só com o LiDAR (o robô não tem encoders) e controle "ir até o ponto".
// Sem dependências do Arduino: testado no PC por tests/test_navegacao.cpp.
//
// Varredura: distância em mm por grau (0 = sem retorno), no referencial do LiDAR:
// 0° = frente do robô, ângulo crescendo no sentido anti-horário (x frente, y esquerda).
#include <math.h>
#include <stdint.h>
#include <initializer_list>

const int VARREDURA = 360;

struct Pose {
  float x = 0, y = 0, th = 0;  // mm, mm, rad (anti-horário)
};

inline float normalizar(float a) { return remainderf(a, 2 * float(M_PI)); }

// cos/sen de cada grau, calculados uma vez (no ESP32 a trigonometria custa caro).
struct Trig {
  float c[VARREDURA], s[VARREDURA];
  Trig() {
    for (int i = 0; i < VARREDURA; i++) c[i] = cosf(i * float(M_PI) / 180), s[i] = sinf(i * float(M_PI) / 180);
  }
};
inline const Trig& trig() {
  static const Trig t;
  return t;
}

// ICP ponto a ponto contra uma varredura de referência fixa (a do momento em que o alvo foi
// escolhido). A busca do vizinho usa o ângulo do ponto: só olha ±JANELA graus da referência.
// ponytail: referência fixa serve dentro de um cômodo; trocar por keyframes se o alvo ficar longe
// a ponto de a varredura atual não se parecer mais com a de referência.
struct Icp {
  static const int JANELA = 12;
  uint16_t rd[VARREDURA];
  float rx[VARREDURA], ry[VARREDURA], ax[VARREDURA], ay[VARREDURA];

  static void cartesiano(const uint16_t* s, float* x, float* y) {
    for (int i = 0; i < VARREDURA; i++) x[i] = s[i] * trig().c[i], y[i] = s[i] * trig().s[i];
  }

  void referencia(const uint16_t* s) {
    for (int i = 0; i < VARREDURA; i++) rd[i] = s[i];
    cartesiano(rd, rx, ry);
  }

  // Refina p (pose do LiDAR atual no referencial da referência), partindo do chute recebido.
  // Retorna a fração dos pontos atuais que casaram com a referência (0 a 1).
  float alinhar(const uint16_t* s, Pose& p) {
    cartesiano(s, ax, ay);
    int validos = 0;
    for (int i = 0; i < VARREDURA; i++) validos += s[i] != 0;
    if (validos < 30) return 0;
    int n = 0;
    for (int it = 0; it < 30; it++) {
      float c = cosf(p.th), sn = sinf(p.th);
      float porta = fmaxf(100, 500 * powf(0.85f, it));  // distância máxima de um par (mm)
      float porta2 = porta * porta;
      float sax = 0, say = 0, sbx = 0, sby = 0, sxx = 0, sxy = 0, syx = 0, syy = 0;
      n = 0;
      for (int i = 0; i < VARREDURA; i++) {
        if (!s[i]) continue;
        float qx = c * ax[i] - sn * ay[i] + p.x, qy = sn * ax[i] + c * ay[i] + p.y;
        int b = lroundf(atan2f(qy, qx) * 180 / float(M_PI));
        // Um vizinho a até `porta` mm fica a no máximo ~porta/distância rad deste ângulo.
        float dq = sqrtf(qx * qx + qy * qy) - porta;
        int w = dq > porta ? fminf(JANELA, porta / dq * 180 / float(M_PI) + 1) : JANELA;
        float melhor = porta2;
        int j = -1;
        for (int k = b - w; k <= b + w; k++) {
          int r = k < 0 ? k + VARREDURA : k >= VARREDURA ? k - VARREDURA : k;
          if (!rd[r]) continue;
          float dx = rx[r] - qx, dy = ry[r] - qy, d = dx * dx + dy * dy;
          if (d < melhor) melhor = d, j = r;
        }
        if (j < 0) continue;
        n++;
        sax += ax[i], say += ay[i], sbx += rx[j], sby += ry[j];
        sxx += ax[i] * rx[j], sxy += ax[i] * ry[j], syx += ay[i] * rx[j], syy += ay[i] * ry[j];
      }
      if (n < 10) return 0;
      float max = sax / n, may = say / n, mbx = sbx / n, mby = sby / n;
      float Sxx = sxx / n - max * mbx, Sxy = sxy / n - max * mby;
      float Syx = syx / n - may * mbx, Syy = syy / n - may * mby;
      float th = atan2f(Sxy - Syx, Sxx + Syy);
      float tx = mbx - (cosf(th) * max - sinf(th) * may);
      float ty = mby - (sinf(th) * max + cosf(th) * may);
      bool parou = fabsf(th - p.th) < 1e-4f && fabsf(tx - p.x) < 1 && fabsf(ty - p.y) < 1;
      p.x = tx, p.y = ty, p.th = th;
      if (parou && porta <= 100) break;
    }
    return float(n) / validos;
  }
};

struct Comando {
  int esq, dir;  // PWM com sinal, -255 a 255
  bool chegou;
  bool semSaida;  // nenhum rumo livre: parar e esperar
};

// Medidas do robô (mm) e velocidades da navegação.
struct Robo {
  float lidarAteCentro;  // LiDAR -> centro do giro (meio entre os eixos)
  float lidarAteFrente;  // LiDAR -> ponta da rampa
  float meiaLargura;     // metade da largura + folga lateral
  float alcance;         // quanto à frente (além da ponta) o caminho precisa estar livre
  float parada;          // a parada de segurança do firmware libera a frente a partir daqui
  float tolerancia;      // distância ao alvo para considerar que chegou
  int vel, giro;         // PWM andando / girando no lugar
};

// O corredor da largura do robô, saindo do centro no rumo dado (rad, relativo à frente),
// está livre de pontos da varredura até `comprimento` mm?
inline bool corredorLivre(const uint16_t* s, float rumo, float comprimento, const Robo& r) {
  float c = cosf(rumo), sn = sinf(rumo);
  for (int i = 0; i < VARREDURA; i++) {
    if (!s[i]) continue;
    float px = s[i] * trig().c[i] - r.lidarAteCentro, py = s[i] * trig().s[i];
    float ao_longo = px * c + py * sn, lateral = -px * sn + py * c;
    if (ao_longo > 0 && ao_longo < comprimento && fabsf(lateral) < r.meiaLargura) return false;
  }
  return true;
}

// Rumo livre mais próximo do alvo, testando de 5 em 5° para os dois lados. `lado` (+1 esquerda,
// -1 direita) guarda para onde o robô já está desviando e é testado primeiro, para ele não
// ficar indeciso diante do obstáculo. Retorna NAN se não houver rumo livre.
// ponytail: desvio reativo (só olha a volta atual); obstáculo em U pode prender o robô até o
// tempo-limite. Se isso incomodar: grade de ocupação + A* sobre as voltas acumuladas.
inline float rumoLivre(const uint16_t* s, float rumoAlvo, float comprimento, const Robo& r, int& lado) {
  for (int k = 0; k <= 36; k++) {
    for (int lad : {lado, -lado}) {
      float rumo = rumoAlvo + lad * k * 5 * float(M_PI) / 180;
      if (corredorLivre(s, rumo, comprimento, r)) {
        if (k) lado = lad;
        return normalizar(rumo);
      }
      if (!k) break;
    }
  }
  return NAN;
}

// Leva o centro do robô até o alvo (gx, gy), no referencial da varredura de referência,
// desviando do que aparece na varredura atual `s`. Gira no lugar se o rumo escolhido estiver a
// mais de 20° ou se a parada de segurança ainda travaria a frente (senão os dois brigam e o robô
// fica parado); caso contrário anda corrigindo o rumo com a diferença de velocidade entre os lados.
inline Comando seguir(const Pose& p, float gx, float gy, const uint16_t* s, const Robo& r, int& lado) {
  float cx = p.x + cosf(p.th) * r.lidarAteCentro, cy = p.y + sinf(p.th) * r.lidarAteCentro;
  float dx = gx - cx, dy = gy - cy, dist = sqrtf(dx * dx + dy * dy);
  if (dist < r.tolerancia) return {0, 0, true, false};
  float frente = r.lidarAteFrente - r.lidarAteCentro;
  float erro = rumoLivre(s, normalizar(atan2f(dy, dx) - p.th), frente + fminf(dist, r.alcance), r, lado);
  if (isnan(erro)) return {0, 0, false, true};
  bool frenteLivre = corredorLivre(s, 0, frente + fminf(r.parada, dist), r);
  if (fabsf(erro) > 0.35f || !frenteLivre)
    return erro > 0 ? Comando{-r.giro, r.giro, false, false} : Comando{r.giro, -r.giro, false, false};
  float k = 1.5f * erro;
  return {int(r.vel * (1 - k)), int(r.vel * (1 + k)), false, false};
}
