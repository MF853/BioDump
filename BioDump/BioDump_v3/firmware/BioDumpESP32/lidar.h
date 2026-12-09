#pragma once
// D500 LiDAR kit (sensor STL-19P, protocolo LD19): pacote de 47 bytes, little-endian.
//   [0]=0x54 [1]=0x2C [2..3] velocidade (graus/s) [4..5] ângulo inicial (0,01°)
//   [6..41] 12 pontos x {distância mm (2 bytes), intensidade (1 byte)}
//   [42..43] ângulo final (0,01°) [44..45] timestamp (ms) [46] CRC-8 dos bytes 0..45
// Sem dependências do Arduino: testado no PC por tests/test_lidar.cpp.
#include <math.h>
#include <stdint.h>

struct Ld19 {
  static const int TAM = 47, PONTOS = 12;
  uint8_t buf[TAM];
  int n = 0;
  uint32_t errosCrc = 0;

  // CRC-8 da LDROBOT (polinômio 0x4D, valor inicial 0).
  static uint8_t crc8(const uint8_t* p, int len) {
    uint8_t crc = 0;
    while (len--) {
      crc ^= *p++;
      for (int i = 0; i < 8; i++) crc = crc & 0x80 ? (crc << 1) ^ 0x4D : crc << 1;
    }
    return crc;
  }

  // Alimente byte a byte; retorna true quando buf contém um pacote completo e válido.
  bool feed(uint8_t b) {
    if (n == 0 && b != 0x54) return false;
    if (n == 1 && b != 0x2C) {
      n = b == 0x54;  // 0x54 repetido pode ser o início real do pacote
      return false;
    }
    buf[n++] = b;
    if (n < TAM) return false;
    n = 0;
    if (crc8(buf, TAM - 1) == buf[TAM - 1]) return true;
    errosCrc++;
    return false;
  }

  uint16_t u16(int i) const { return buf[i] | buf[i + 1] << 8; }
  uint16_t grausPorSegundo() const { return u16(2); }
  uint16_t distancia(int i) const { return u16(6 + 3 * i); }
  // Ângulo do ponto i em graus [0, 360), interpolado como no SDK da LDROBOT.
  float angulo(int i) const {
    uint16_t a0 = u16(4), a1 = u16(42);
    float a = a0 + (a1 + 36000 - a0) % 36000 / float(PONTOS - 1) * i;
    return fmodf(a, 36000) / 100;
  }
};

// Ponto do LiDAR dentro do corredor à frente do robô? Retorna a distância até o para-choque
// (mm) ou -1 se estiver fora. O LiDAR fica no mastro traseiro, então um setor angular
// não serve: o corredor é um retângulo com a largura do robô.
//   frenteGraus: ângulo do LiDAR que aponta para a frente do robô
//   lidarAteFrente: distância do centro do LiDAR até o ponto mais à frente do robô (mm)
//   alcance: quanto além do para-choque o corredor se estende (mm)
//   meiaLargura: metade da largura do corredor (mm)
inline float noCorredor(float grausLidar, float mm, float frenteGraus, float lidarAteFrente,
                        float alcance, float meiaLargura) {
  float a = (grausLidar - frenteGraus) * float(M_PI) / 180;
  float x = mm * cosf(a), y = mm * sinf(a);
  if (x < lidarAteFrente || x > lidarAteFrente + alcance || fabsf(y) > meiaLargura) return -1;
  return x - lidarAteFrente;
}
