# Colchão Inteligente — Controle Fuzzy PD

Projeto acadêmico da disciplina C213, desenvolvido para simular o controle automático de pressão de um colchão inteligente utilizando ESP32, lógica Fuzzy e monitoramento pelo Node-RED.

Assista a apresentação do projeto: [https://youtu.be/ME_RQUlv8c8]

Alunas: 
Aline dos Santos,
Isabel Francine Mendes,
Natália Batista

## Objetivo

Manter a pressão do colchão próxima ao valor definido pelo usuário (setpoint), mesmo na presença de perturbações que representam variações de carga sobre o sistema.

## Funcionamento

O controlador Fuzzy PD utiliza o método de inferência Mamdani, com 25 regras, tendo como entradas o erro de pressão e a variação do erro. A saída do controlador, com polarização em função do setpoint, atua sobre a planta simulada, buscando reduzir o erro e estabilizar a pressão.

O ESP32 executa o controle e a simulação da planta no Wokwi. Os dados são enviados via MQTT ao Node-RED, que disponibiliza uma interface gráfica para acompanhamento do sistema em tempo real.


## Componentes da simulação

| Componente | Função | GPIO |
| --- | --- | --- |
| ESP32 | Executa o controlador e a comunicação MQTT | — |
| Potenciômetro SP | Ajusta a pressão desejada | 34 |
| Potenciômetro de perturbação | Simula variações de carga | 35 |
| Servo motor | Representa a atuação do sistema | 18 |
| LED verde | Indica insuflação | 2 |
| LED vermelho | Indica alívio de pressão | 4 |

## Tecnologias utilizadas

- ESP32 e Arduino/C++
- Wokwi
- Lógica Fuzzy PD (Mamdani)
- MQTT (Mosquitto)
- Node-RED e FlowFuse Dashboard 2.0

## Estrutura do repositório

```text
controle-fuzzy/
├── wokwi/
│   ├── diagram.json
│   ├── sketch.ino
│   └── libraries.txt
├── node-red/
│   ├── flows.json
│   ├── package.json
│   └── package-lock.json
└── README.md
```

## Como executar

### 1. Simulação no Wokwi

1. Acesse [wokwi.com](https://wokwi.com/).
2. Abra ou crie um projeto ESP32 e adicione os arquivos da pasta `wokwi/`.
3. Inicie a simulação.
4. Ajuste os potenciômetros para observar a resposta do controlador.

### 2. Node-RED

Pré-requisitos: Node.js, npm e Node-RED instalados.

Na raiz do repositório, execute:

```bash
cd node-red
npm ci
node-red --userDir . flows.json
```

Após a inicialização, acesse:

- **Editor:** http://localhost:1880
- **Dashboard:** http://localhost:1880/colchao-real

### 3. Comunicação MQTT

A comunicação entre o ESP32 e o Node-RED utiliza o broker público Mosquitto:

| Configuração | Valor |
| --- | --- |
| Broker | `test.mosquitto.org` |
| Porta | `1883` |
| Protocolo | MQTT |

Mantenha a simulação e o Node-RED em execução simultaneamente, com acesso à internet. Por se tratar de um broker público sem TLS nessa porta, a configuração é destinada à demonstração acadêmica e não ao uso com dados sensíveis.

## Resultados dos testes

Foram avaliados nove cenários, combinando três valores de setpoint e três níveis de perturbação. O critério de aprovação foi um desvio estacionário de até ±2 mmHg em relação ao setpoint.

| Setpoint (mmHg) | Perturbação (mmHg) | Pressão final (mmHg) | Erro (mmHg) |
| ---: | ---: | ---: | ---: |
| 30 | 0 | 31,34 | +1,34 | 
| 30 | ≈ 4 | 31,60 | +1,60 |
| 30 | ≈ 8 | 31,86 | +1,86 | 
| 50 | 0 | 50,11 | +0,11 | 
| 50 | ≈ 4 | 50,35 | +0,35 | 
| 50 | ≈ 8 | 50,60 | +0,60 | 
| 80 | 0 | 78,27 | −1,73 | 
| 80 | ≈ 4 | 78,50 | −1,50 | 
| 80 | ≈ 8 | 78,72 | −1,28 | 

Os níveis de perturbação são aproximados devido ao ajuste manual do potenciômetro. O desvio apresentado na tabela corresponde à pressão final menos o setpoint.

Todos os nove cenários atenderam ao critério estabelecido, com desvio absoluto máximo de **1,86 mmHg**.

## Considerações finais

Os resultados demonstram que o controlador Fuzzy PD foi capaz de manter a pressão dentro da tolerância estabelecida nos cenários simulados. A integração com o Node-RED permite acompanhar o comportamento do controlador e a resposta da planta em tempo real.

O projeto foi desenvolvido em ambiente de simulação, sem validação em um colchão físico.
