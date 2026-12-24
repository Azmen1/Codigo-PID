# Codigo-PID — Controle PID de Velocidade de Motor DC (Arduino)

Controlador PID em malha fechada para velocidade angular (`rad/s`) de motor DC com **medição híbrida M/T por encoder**, desenvolvido para Arduino (ex.: Arduino Uno).

## Pinagem

| Constante | Pino | Função |
| --- | --- | --- |
| `ENCODER_PIN` | `2` | Entrada do sinal do encoder (interrupção externa) |
| `EEP` | `3` | Enable / PWM do driver |
| `IN1` | `4` | Sentido 1 (sem PWM no Arduino Uno) |
| `IN2` | `5` | Sentido 2 |

> **Observação de hardware:** se estiver usando um driver **DRV8833**, mantenha `nSLEEP` em `HIGH` e envie o PWM nos pinos `IN1`/`IN2` usando pinos PWM do Arduino Uno (`3, 5, 6, 9, 10, 11`).

## Recursos implementados

- **Período de amostragem (`Ts`):** `100 ms` (`INTERVALO_PID_MS`)
- **Medição híbrida M/T:** calcula a velocidade pelo tempo exato entre pulsos em microssegundos, reduzindo o erro de quantização da janela fixa.
- **Debounce na interrupção:** `1500 µs` (`DEBOUNCE_PULSO_US`) para rejeitar ruído/EMI/bounce (suporta até ~`349 rad/s` / ~`3330 RPM` com `12` pulsos/volta).
- **Timeout de parada:** `1,5 s` (`TIMEOUT_PARADO_US`) sem pulsos zera a velocidade estimada (com teto físico enquanto aguarda o próximo pulso).
- **Termo derivativo na medição:** evita *derivative kick* em mudanças bruscas de setpoint, com filtro passa-baixa (`DERIV_FILTER_ALPHA = 0.25`).
- **Anti-windup condicional:** congela a integração quando a saída está saturada (`0` ou `255`) e limita `dt` de integração (`0,5 s`).
- **Setpoint via Serial não-bloqueante:** buffer fixo em C (sem `String` dinâmica) para alterar a referência em tempo real.

## Parâmetros de sintonia

Ganhos atuais (para `Ts = 100 ms` com medição híbrida M/T):

```cpp
float kp = 5.0f;
float ki = 10.0f;
float kd = 0.25f;
```

Histórico de sintonia registrado no código (`Ts = 3000 ms`, `Ku = 9.05`, `Pu = 6.0`):

| Método | Kp | Ki | Kd |
| --- | --- | --- | --- |
| Ziegler–Nichols P | `4.525` | — | — |
| Ziegler–Nichols PI | `4.0725` | `0.8145` | — |
| Ziegler–Nichols PID | `5.43` | `1.086` | `4.0725` |
| Tyreus–Luyben PI | `2.828125` | `0.21425189` | — |
| Tyreus–Luyben PID | `4.11363636` | `0.31163912` | `3.91774892` |

## Como usar

1. Abra `pid_motor/pid_motor.ino` no **Arduino IDE** (o sketch segue a convenção de pasta com o mesmo nome do `.ino`).
2. Ajuste `PULSOS_POR_VOLTA` (padrão `12.0f`) e os ganhos `kp`, `ki`, `kd` conforme o seu conjunto motor + encoder.
3. Faça o upload para a placa e abra o **Serial Plotter** ou **Serial Monitor** em **`9600 baud`**.
4. A telemetria é enviada a cada `200 ms` no formato:
   ```text
   Setpoint:20.00,Medido:19.85,PWM:142
   ```
5. Para alterar o setpoint ao vivo, envie um número seguido de quebra de linha (ex.: `15` ou `0` para parar o motor). O valor é limitado entre `0` e `300 rad/s`.

## Licença

Distribuído sob a licença **MIT** — veja [LICENSE](LICENSE).
