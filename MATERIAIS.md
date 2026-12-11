# Lista de materiais

Levantada a partir do firmware ([drone/drone.ino](drone/drone.ino), [controle/controle.ino](controle/controle.ino)) e do script do frame ([ferramentas/frame_final/frame_final.py](ferramentas/frame_final/frame_final.py)).

Itens marcados com ⚠ não estão especificados no projeto (modelo ou valor a confirmar).

## Drone

| Qtd | Item | Observação |
|---|---|---|
| 1 | ESP32-S3 DevKit | Controladora de voo |
| 1 | Módulo MPU-6050 (GY-521) | I²C: SDA no GPIO 8, SCL no GPIO 9. Fixado direto no frame, sem espuma |
| 4 | Motor brushless ⚠ | Fixação por 3 furos M2.5 num círculo de 11,55 mm, eixo/clipe até 6 mm. 2 giram CW (M1, M3) e 2 CCW (M2, M4) |
| 4 | ESC com entrada PWM ⚠ | Sinal PWM de 500 Hz (1000–2000 µs) nos GPIOs 4, 5, 6 e 7 (M1–M4) |
| 2 + 2 | Hélices CW + CCW ⚠ | Motores a 160 mm entre centros vizinhos (226 mm na diagonal). Vale ter um jogo reserva |
| 1 | Bateria LiPo ⚠ | Presa por fita nos 2 rasgos de 22 mm. Hoje está ~1 cm à frente do ponto ideal |
| 1 | Conector da bateria (XT30 ou JST) ⚠ | Compatível com a bateria |
| 1 | Regulador de 5 V (BEC) ⚠ | Para alimentar o ESP32 pela bateria. Pode não ser preciso se um dos ESCs já tiver BEC |
| 4 | LEDs + resistores de ~220 Ω | GPIOs 10–13 (indicam o estado: armado, pairar etc.) |
| 1 | Frame impresso em PETG | Peça única do `frame_final.py`, impressa de cabeça para baixo e sem suporte |
| 1 | Placa da eletrônica ("cruz") | Montada sobre os espaçadores |
| 4 | Espaçadores M3 + parafusos/porcas M3 | 4 furos na diagonal, a 20 mm do centro |
| 12 | Parafusos M2.5 | 3 por motor. O comprimento depende da espessura do suporte (4 mm) |
| 1 | Fita de velcro para a bateria | — |
| — | Fios de silicone (18–22 AWG para potência, 26–28 AWG para sinal), espaguete termorretrátil e estanho | — |

## Controle (rádio)

| Qtd | Item | Observação |
|---|---|---|
| 1 | ESP32-S3 DevKit | ESP-NOW com o drone. Também faz a ponte USB com o PC |
| 2 | Módulo joystick analógico (KY-023 ou similar) | GPIOs 1 e 2 (yaw e throttle), 3 e 4 (roll e pitch) |
| 6 | Botões táteis | GPIOs 5–10 (LEVE, MÉDIO, AVANÇADO, AUX1 armar, AUX2 pairar, AUX3 calibrar). Usam o pull-up interno, então não precisam de resistor |
| 5 | LEDs: verde, azul, amarelo e 2 vermelhos | GPIOs 11–15. O vermelho do GPIO 15 avisa bateria baixa do drone |
| 5 | Resistores de ~220 Ω | Para os LEDs |
| 1 | Alimentação ⚠ | Cabo USB do PC (como é usado hoje) ou powerbank |
| 1 | Placa perfurada ou protoboard + caixa | — |

## Ferramentas e consumíveis

- Ferro de solda, multímetro, alicates e chaves Allen ou Phillips do tamanho dos parafusos
- Carregador de LiPo com balanceamento, mais uma bateria reserva
- Filamento PETG
- Cabo USB-C (para gravar o firmware e ligar o controle ao PC)
- Software: arduino-cli com o core esp32, Python com `pyserial` e Autodesk Fusion

## Opcionais

- Divisor resistivo (por exemplo 10 kΩ + 10 kΩ) num pino ADC, para medir a bateria. Hoje a tensão está fixa no código (`t.tensao = 4.10f`, marcado como `TODO` em `drone/drone.ino`)
- Sensor de fluxo óptico PMW3901 e sensor de distância VL53L1X, para segurar posição e altura (previstos no [PLANO.md](PLANO.md))
