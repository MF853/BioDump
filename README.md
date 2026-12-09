# Robotica LIDAR — BioDump

Projeto de robótica que reúne o **BioDump**, um robô móvel para coleta e descarte de resíduos em uma clínica, e ferramentas para leitura e visualização de um LiDAR 2D.

O repositório contém três partes que podem ser utilizadas separadamente: a simulação no CoppeliaSim, o firmware do robô com ESP32 e o visualizador LiDAR em Python.

![Modelo do BioDump](BioDump/BioDump_v3/documentacao/BioDump_completo.png)

## Navegação

- [Estrutura do projeto](#estrutura-do-projeto)
- [Modelo 3D e simulação](#modelo-3d-e-simulação)
- [Firmware ESP32](#firmware-esp32)
- [Testes no computador](#testes-no-computador)
- [Visualizador LiDAR em Python](#visualizador-lidar-em-python)
- [Documentação e resultados](#documentação-e-resultados)
- [Configurações de desenvolvimento](#configurações-de-desenvolvimento)

## Estrutura do projeto

```text
Robotica_LIDAR/
├── BioDump/
│   ├── README.md                      # Detalhes do modelo e da missão simulada
│   └── BioDump_v3/
│       ├── firmware/BioDumpESP32/      # Programa embarcado e interface web
│       ├── tests/                     # Testes C++ do LiDAR e da navegação
│       ├── simulacao/                 # Cena, controlador Lua e ferramentas Python
│       ├── documentacao/              # Imagens, apresentação e resultados
│       ├── VISUALIZAR_MODELO.html      # Modelo 3D para abrir no navegador
│       ├── ABRIR_SIMULACAO.cmd         # Atalho para CoppeliaSim no Windows
│       └── requirements.txt           # Dependências das ferramentas da simulação
├── Visualize-data-from-Lidar-LD19_Matplotlib-Python/
│   ├── main.py                        # Leitura serial e gráfico polar ao vivo
│   ├── CalcLidarData.py                # Conversão dos dados recebidos
│   └── requirements.txt               # Dependências do visualizador LiDAR
├── .agents/                           # Configurações e skills do Codex
├── .claude/                           # Configurações e ferramentas do Claude Flow
├── AGENTS.md                          # Instruções de colaboração no projeto
└── CLAUDE.md                          # Instruções para o ambiente Claude
```

Para obter os arquivos:

```bash
git clone https://github.com/MF853/BioDump.git Robotica_LIDAR
cd Robotica_LIDAR
```

Os comandos abaixo partem da raiz do repositório, salvo indicação diferente. Cada ferramenta Python possui suas próprias dependências; use ambientes virtuais separados.

## Modelo 3D e simulação

### Explorar o modelo no navegador

Abra [VISUALIZAR_MODELO.html](BioDump/BioDump_v3/VISUALIZAR_MODELO.html) em um navegador. O visualizador permite girar e aproximar o modelo e inspecionar seus componentes, sem iniciar o CoppeliaSim.

### Executar a missão no CoppeliaSim

Use **CoppeliaSim Edu 4.10.0** ou uma versão compatível:

1. Abra o CoppeliaSim e selecione **File → Open scene**.
2. Escolha [BioDump_clinica.ttt](BioDump/BioDump_v3/simulacao/BioDump_clinica.ttt).
3. Pressione **Play** para iniciar e **Stop** para encerrar.

No Windows, [ABRIR_SIMULACAO.cmd](BioDump/BioDump_v3/ABRIR_SIMULACAO.cmd) também abre a cena, caso o simulador esteja instalado no caminho configurado no arquivo. A cena pronta não exige Python.

A missão percorre três pontos de coleta, transporta cargas fictícias até a estação de descarte, abre o alçapão e retorna à base. O [controlador Lua](BioDump/BioDump_v3/simulacao/controlador.lua) usa A* em um mapa conhecido e a pose fornecida pelo simulador.

### Regenerar a cena e repetir a validação

Para usar os scripts Python, crie um ambiente dentro de `BioDump_v3`:

```bash
cd BioDump/BioDump_v3
python -m venv .venv
```

Ative com `source .venv/bin/activate` no Linux/macOS ou `.venv\Scripts\Activate.ps1` no PowerShell. Depois:

```bash
python -m pip install -r requirements.txt
```

Inicie uma **instância dedicada** do CoppeliaSim com a API remota ZeroMQ na porta `23020`. Na mesma pasta e com o ambiente ativado:

```bash
python simulacao/criar_cena.py --instancia-dedicada
python simulacao/validar_simulacao.py
```

O gerador substitui a cena aberta nessa instância. Salve qualquer trabalho antes de usá-lo. Para substituir um BioDump já existente, consulte a opção `--rebuild`. A validação atualiza resultados em `documentacao/`.

Mais detalhes estão no [README do BioDump](BioDump/README.md).

## Firmware ESP32

O [firmware](BioDump/BioDump_v3/firmware/BioDumpESP32/) controla quatro motores, agrupados por lado em um L298N, um servo MG995 para o alçapão e a leitura do LiDAR. A interface web permite visualizar a varredura, mover o robô, escolher um ponto de destino e descartar a carga.

| Arquivo | Responsabilidade |
|---|---|
| [BioDumpESP32.ino](BioDump/BioDump_v3/firmware/BioDumpESP32/BioDumpESP32.ino) | Motores, servo, comunicação Wi-Fi, interface web e integração dos sensores |
| [lidar.h](BioDump/BioDump_v3/firmware/BioDumpESP32/lidar.h) | Leitura e validação CRC dos pacotes no formato LD19 |
| [navegacao.h](BioDump/BioDump_v3/firmware/BioDumpESP32/navegacao.h) | Localização relativa por ICP e controle até um ponto com desvio de obstáculos simples |

A montagem descrita no firmware usa um D500; o leitor implementa o formato de pacotes LD19. Confira o protocolo e as características elétricas do seu sensor antes da ligação.

### Pinagem configurada

| Função | GPIO do ESP32 |
|---|---|
| L298N — IN1 / IN2, lado esquerdo | 27 / 26 |
| L298N — IN3 / IN4, lado direito | 25 / 33 |
| Sinal do servo MG995 | 32 |
| RX do LiDAR, conectado ao TX do sensor | 13 |

O LiDAR usa UART a **230400 baud**. O monitor serial de diagnóstico usa **115200 baud**. Confira alimentação, terra comum e dimensionamento dos drivers antes de energizar motores e servo.

### Compilar e gravar

Abra `BioDump/BioDump_v3/firmware/BioDumpESP32/BioDumpESP32.ino` na Arduino IDE, selecione a placa ESP32 e instale a biblioteca **ESP32Servo**. A compilação foi verificada com o core **esp32 2.0.17** e **ESP32Servo 3.2.1**.

Com essas dependências instaladas, também é possível compilar pela Arduino CLI:

```bash
arduino-cli compile --fqbn esp32:esp32:esp32 BioDump/BioDump_v3/firmware/BioDumpESP32
```

Para gravar pela IDE, selecione a porta da placa e use **Upload**.

### Conectar pelo celular

1. Ligue o ESP32 e conecte o celular à rede **BioDump**.
2. Use a senha fixa **`biodump123`**.
3. Abra o endereço HTTP exibido no monitor serial, normalmente **http://192.168.4.1**.
4. Use os botões de direção ou toque no mapa e selecione **Ir até o ponto**. O botão **Descartar carga** aciona o alçapão.

A senha é pública neste repositório; quem se conectar à rede poderá acessar os comandos do robô.

O firmware estima a posição pelo LiDAR, sem encoders. A navegação usa uma varredura de referência local e não implementa o mapa global A* da simulação. Antes do uso físico, calibre a orientação e os deslocamentos do LiDAR, os sentidos dos motores, as velocidades e os ângulos do alçapão nas constantes do `.ino`. O comando serial `a <graus>` auxilia no ajuste do servo antes de amarrar o cabo.

## Testes no computador

Os testes C++ exercitam o leitor LiDAR e a navegação sem depender do Arduino ou do CoppeliaSim. É necessário um compilador com suporte a C++17, como `g++`.

Na raiz do repositório, execute no Linux/macOS:

```bash
g++ -std=c++17 -I BioDump/BioDump_v3/firmware/BioDumpESP32 BioDump/BioDump_v3/tests/test_lidar.cpp -o /tmp/biodump_test_lidar
/tmp/biodump_test_lidar

g++ -std=c++17 -O2 -I BioDump/BioDump_v3/firmware/BioDumpESP32 BioDump/BioDump_v3/tests/test_navegacao.cpp -o /tmp/biodump_test_nav
/tmp/biodump_test_nav
```

- **LiDAR:** verifica pacotes, CRC, ângulos, distâncias e detecção de obstáculos.
- **Navegação:** gera varreduras de um cômodo simulado e verifica localização, desvio e chegada ao destino.

Esses testes não substituem a calibração nem os ensaios com o robô físico.

## Visualizador LiDAR em Python

A pasta [Visualize-data-from-Lidar-LD19_Matplotlib-Python](Visualize-data-from-Lidar-LD19_Matplotlib-Python/) contém uma ferramenta independente para conectar um LD19 ao computador por serial e visualizar os pontos em um gráfico polar do Matplotlib.

```bash
cd Visualize-data-from-Lidar-LD19_Matplotlib-Python
python -m venv .venv
```

Ative esse ambiente virtual e execute:

```bash
python -m pip install -r requirements.txt
python main.py
```

Antes de iniciar, ajuste `com_port` em [main.py](Visualize-data-from-Lidar-LD19_Matplotlib-Python/main.py) para a porta do sensor. O padrão atual é `/dev/ttyUSB0` no Linux; no Windows, use a porta correspondente, como `COM5`. A comunicação está configurada para **230400 baud**. Pressione **E** com o gráfico em foco para sair.

O arquivo de dependências desse visualizador fixa versões antigas, como NumPy 1.20.1 e Matplotlib 3.3.4; a instalação pode exigir uma versão de Python compatível com esses pacotes. Não misture esse ambiente com o da simulação, que usa versões mais recentes.

## Documentação e resultados

A pasta [documentacao/](BioDump/BioDump_v3/documentacao/) reúne:

- Imagens do modelo, da eletrônica e das etapas da simulação.
- Apresentação `BioDump_5_slides.pptx`.
- Relatórios `validacao_simulacao.json` e `validacao_eletronica.json`.
- Trajetórias registradas em `trajetoria.csv` e `trajetoria_residuo.json`.

Os resultados registrados descrevem a simulação. O modelo eletrônico é uma referência visual; os ensaios do firmware e da montagem física são uma etapa separada.

## Configurações de desenvolvimento

As pastas `.agents/` e `.claude/`, junto com `AGENTS.md` e `CLAUDE.md`, orientam ferramentas de assistência ao desenvolvimento. Elas não são necessárias para executar a cena, compilar o firmware ou visualizar os dados do LiDAR.

Ambientes virtuais, caches, credenciais locais e registros de execução das ferramentas são excluídos do versionamento pelo `.gitignore`.

## Referências

- [Documentação detalhada do BioDump e equipe](BioDump/README.md).
- [README original do visualizador LiDAR](Visualize-data-from-Lidar-LD19_Matplotlib-Python/README.md).
- [Projeto de origem do BioDump](https://github.com/LaisOli22/BioDump).
- [Informações do LD19](https://www.waveshare.com/wiki/DTOF_LIDAR_LD19).
