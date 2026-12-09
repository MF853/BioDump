# BioDump

Robô móvel conceitual para coleta e descarte de resíduos em uma clínica. O projeto reúne um modelo mecânico imprimível, referências visuais de componentes eletrônicos, um visualizador 3D offline e uma simulação de missão no CoppeliaSim.

Elementos de Robótica

Grupo:
Alysson Fernandes, 
Ian Teixeira,
Jean Felipe, 
Laís Oliveira, 
Márcio Medeiros, 
Weslley Mattheus

## Visão geral

O BioDump percorre três pontos de coleta (Sala 101, Laboratório e Sala 102), segue até uma estação de descarte e retorna à base. A carga é representada na cena por uma esfera rígida fictícia. O descarte acontece pela **frente do robô**: o fundo articulado da cuba abre e conduz a carga por uma calha até o recipiente.

![Modelo completo do BioDump](BioDump_v3/documentacao/BioDump_completo.png)

O projeto está em [`BioDump_v3/`](BioDump_v3/).

## Componentes eletrônicos

![Vista dos componentes eletrônicos de referência](BioDump_v3/documentacao/BioDump_eletronica.png)

| Componente | Papel previsto |
|---|---|
| Computador embarcado de navegação | Planejamento de rotas, mapa e processamento do LiDAR |
| ESP32 | Controle previsto de motores, sensores e comunicação |
| Quatro motorredutores com encoders | Tração e medição de rotação das rodas |
| Dois módulos drivers de motores | Acionamento dos quatro motores |
| Bateria 2S, placa de proteção e fusível/chave geral | Alimentação e proteção a dimensionar |
| Conversores DC-DC | Alimentação regulada para lógica e servo |
| Servo do alçapão | Acionamento previsto do carretel e cabo da porta |
| IMU e microSD | Referências para orientação e armazenamento de registros |
| Dois sensores frontais de proximidade | Referências para detecção frontal |
| LiDAR 2D | Referência para navegação futura |
| Botão de parada e chicotes | Representações visuais; circuito e conexões não estão implementados |


## Etapas da simulação

![Cena da clínica no CoppeliaSim](BioDump_v3/documentacao/Coppelia_clinica.png)

1. **Navegação até a coleta:** o controlador calcula um caminho A* em um mapa conhecido e move o robô para cada sala.
2. **Coleta representada:** o robô espera três segundos; a cena cria uma esfera rígida fictícia na cuba.
3. **Deslocamento ao expurgo:** o robô segue até a estação. Raios de proximidade detectam obstáculos; uma pessoa atravessa a clínica e o robô deve aguardar sua passagem.
4. **Acoplamento e descarte:** o controlador verifica a posição na estação, abre o alçapão até 35° e aguarda a carga chegar ao recipiente.
5. **Fechamento e próxima tarefa:** o alçapão fecha e o ciclo se repete para as três salas.
6. **Retorno à base:** após os três descartes, o robô volta à base e encerra a missão.

| Coleta e espera pela carga | Abertura do alçapão e descarte |
|---|---|
| ![Robô na etapa de coleta](BioDump_v3/documentacao/Coppelia_etapa_1.png) | ![Robô durante o descarte](BioDump_v3/documentacao/Coppelia_etapa_2.png) |
| ![Outra etapa da missão](BioDump_v3/documentacao/Coppelia_etapa_3.png) | ![Missão em andamento](BioDump_v3/documentacao/Coppelia_etapa_4.png) |

Na validação registrada, a missão concluiu os três descartes e retornou à base em aproximadamente **343 s** de tempo simulado, percorrendo **38,05 m**. O teste registrou uma parada diante da pessoa e zero violações de parede no percurso humano. Esses resultados descrevem a cena, não certificam segurança física.

O controlador usa pose fornecida pelo simulador e movimento diferencial ideal. A simulação não implementa SLAM, MQTT, dinâmica real dos pneus, controle elétrico do servo, bateria real ou deformação de sacolas. Veja [`validacao_simulacao.json`](BioDump_v3/documentacao/validacao_simulacao.json) e [`trajetoria.csv`](BioDump_v3/documentacao/trajetoria.csv) para os dados registrados.

## Como abrir e executar

### Com CoppeliaSim

É necessário o **CoppeliaSim Edu 4.10.0** ou compatível.

1. Abra `BioDump_v3/ABRIR_SIMULACAO.cmd`. Se o CoppeliaSim estiver instalado no caminho padrão configurado no arquivo, a cena será aberta automaticamente.
2. Caso contrário, abra o CoppeliaSim, escolha **File → Open scene** e selecione `BioDump_v3/simulacao/BioDump_clinica.ttt`.
3. Pressione **Play** para executar a missão. Use o botão **Ver / ocultar interior eletronico** na interface da cena para alternar a visualização dos componentes.
4. Para parar, pressione **Stop**.

A cena `.ttt` já inclui o controlador e pode ser executada sem Python. Para **regenerar** a cena ou repetir a validação automatizada, instale Python e as dependências:

```powershell
cd BioDump_v3
python -m venv .venv
.\.venv\Scripts\Activate.ps1
python -m pip install -r requirements.txt
```

Inicie uma instância dedicada do CoppeliaSim na porta `23020`, sem uma cena que precise preservar. Em outro terminal, com o ambiente virtual ativado:

```powershell
cd BioDump_v3
.\.venv\Scripts\Activate.ps1
python simulacao/criar_cena.py --instancia-dedicada
```

Para executar os testes e atualizar os resultados da validação:

```powershell
python simulacao/validar_simulacao.py
```

O gerador conecta-se à instância dedicada e substitui a cena que estiver aberta nela. Não use essa opção em uma instância com trabalho não salvo. A opção `--rebuild` só é necessária para substituir um BioDump já existente nessa instância.

### Sem CoppeliaSim

É possível abrir `BioDump_v3/VISUALIZAR_MODELO.html` em um navegador para explorar o modelo 3D sem instalar ou iniciar o CoppeliaSim. Use o mouse para girar e aproximar; o visualizador também permite inspecionar os componentes eletrônicos e alternar a visibilidade de partes do robô.

Sem o CoppeliaSim, **não é possível executar a missão dinâmica**: o controlador Lua, o movimento, os sensores e o descarte dependem do simulador. Ainda é possível consultar as imagens, a trajetória e os resultados pré-gerados em `BioDump_v3/documentacao/`.

## Arquivos principais

- [`VISUALIZAR_MODELO.html`](BioDump_v3/VISUALIZAR_MODELO.html) — visualizador 3D offline.
- [`simulacao/BioDump_clinica.ttt`](BioDump_v3/simulacao/BioDump_clinica.ttt) — cena pronta para executar no CoppeliaSim.
- [`simulacao/controlador.lua`](BioDump_v3/simulacao/controlador.lua) — estados da missão, navegação e controle do descarte.
- [`documentacao/`](BioDump_v3/documentacao/) — imagens e resultados registrados.
