# Cenário 1: reta a velocidade controlada

Reta de 0.534 m, v_max = 0.1 m/s, a_max = 0.25 m/s², ferramenta para baixo, DLS com λ adaptativo, K = 10 s⁻¹.

| Execução | Duração | Erro máx. | Erro médio (v constante) | Erro de velocidade (v constante) | Erro de orientação máx. | σ_min mínimo | max q̇ | max torque | Limite de posição atuou? |
|---|---|---|---|---|---|---|---|---|---|
| ponto final a 24 cm | 5.74 s | 0.80 mm | 0.72 mm | 1.14 mm/s | 0.106° | 0.125 | 23°/s | 8.7 N·m | não |
| variante: ponto final a 27 cm | 5.77 s | 2.07 mm | 0.73 mm | 1.17 mm/s | 0.721° | 0.114 | 23°/s | 8.7 N·m | sim (1 junta) |

Na variante, a pose final exige o punho 1 em 78.8°: dentro do limite real de 80° (o modelo deixaria ir até 87°), mas dentro da margem de segurança de 2°. O controlador zerou a velocidade dessa junta ao entrar na margem e a ponta parou 2.0 mm antes do fim da reta. Por isso o cenário principal termina 3 cm mais baixo.
