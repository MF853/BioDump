// g++ -std=c++17 -I firmware/BioDumpESP32 tests/test_lidar.cpp -o /tmp/test_lidar && /tmp/test_lidar
#include <assert.h>
#include <stdio.h>
#include "lidar.h"

// Monta um pacote LD19 válido: ângulo 10,00° a 21,00°, ponto i a (1000 + i) mm.
static void pacote(uint8_t* p) {
  uint8_t base[Ld19::TAM] = {0x54, 0x2C, 0x10, 0x0E, 0xE8, 0x03};  // 3600 °/s, 1000 (10,00°)
  for (int i = 0; i < Ld19::PONTOS; i++) {
    base[6 + 3 * i] = (1000 + i) & 0xFF;
    base[7 + 3 * i] = (1000 + i) >> 8;
    base[8 + 3 * i] = 200;
  }
  base[42] = 0x34, base[43] = 0x08;  // 2100 (21,00°)
  base[46] = Ld19::crc8(base, Ld19::TAM - 1);
  for (int i = 0; i < Ld19::TAM; i++) p[i] = base[i];
}

int main() {
  // Primeiros valores da tabela CRC publicada pela LDROBOT.
  const uint8_t tabela[] = {0x00, 0x4d, 0x9a, 0xd7, 0x79, 0x34, 0xe3, 0xae};
  for (uint8_t i = 0; i < 8; i++) assert(Ld19::crc8(&i, 1) == tabela[i]);

  uint8_t p[Ld19::TAM];
  pacote(p);
  Ld19 l;
  // Lixo e um 0x54 repetido antes do cabeçalho não podem atrapalhar.
  const uint8_t lixo[] = {0x00, 0x2C, 0x54, 0x54};
  for (uint8_t b : lixo) assert(!l.feed(b));
  int ok = 0;
  for (int i = 1; i < Ld19::TAM; i++) ok += l.feed(p[i]);
  assert(ok == 1);
  assert(l.grausPorSegundo() == 3600);
  assert(l.distancia(0) == 1000 && l.distancia(11) == 1011);
  assert(fabsf(l.angulo(0) - 10) < 0.01f && fabsf(l.angulo(11) - 21) < 0.01f);

  // CRC errado: descarta e conta.
  p[10] ^= 1;
  for (int i = 0; i < Ld19::TAM; i++) assert(!l.feed(p[i]));
  assert(l.errosCrc == 1);

  // Pacote que cruza 0°: 355,00° -> 5,00°.
  pacote(p);
  p[4] = 0xAC, p[5] = 0x8A, p[42] = 0xF4, p[43] = 0x01;
  p[46] = Ld19::crc8(p, Ld19::TAM - 1);
  for (int i = 0; i < Ld19::TAM; i++) l.feed(p[i]);
  assert(fabsf(l.angulo(0) - 355) < 0.01f && fabsf(l.angulo(11) - 5) < 0.01f);

  // Corredor: LiDAR 320 mm atrás do para-choque, alcance 420 mm, meia largura 202 mm.
  assert(fabsf(noCorredor(0, 500, 0, 320, 420, 202) - 180) < 0.5f);  // bem à frente
  assert(noCorredor(0, 300, 0, 320, 420, 202) < 0);    // dentro do próprio robô
  assert(noCorredor(0, 800, 0, 320, 420, 202) < 0);    // além do alcance
  assert(noCorredor(180, 500, 0, 320, 420, 202) < 0);  // atrás
  assert(noCorredor(45, 600, 0, 320, 420, 202) < 0);   // y = 424 mm: fora da largura
  assert(noCorredor(90, 500, 90, 320, 420, 202) >= 0); // frente do robô no ângulo 90° do LiDAR
  assert(noCorredor(350, 500, 0, 320, 420, 202) >= 0); // -10°: y = -87 mm, dentro
  puts("ok");
}
