# Parte B: múltiplas soluções e casos de falha

## Pose de exemplo: ponta em [ 0.023 -0.133  0.213] m

Soluções dentro dos limites: **2**

- Solução 1 (base de costas, braço inclinado para trás): q = (136.6, 11.8, -38.7, 86.2, 53.7, -41.3)°; colisão: centrifuga_corpo x link02, centrifuga_corpo x link02, centrifuga_corpo x link02; distância até home: 3.42 rad
- Solução 2 (base de frente para o alvo): q = (-43.4, 88.2, -38.7, 71.2, -53.7, 138.7)°; colisão: nenhuma; distância até home: 3.34 rad ← **escolhida**

Critério de escolha: entre as soluções sem colisão, a mais próxima da configuração atual do robô (menor movimento das juntas).

Sem os limites das juntas, a mesma pose tem **8** soluções distintas (arranjos de base, cotovelo e punho). Os limites do Z1 (J2 de 0 a 170°, J3 só negativo, J4 ±87°, J5 ±77°) eliminam as outras.

## Casos de falha

- Posição fora do alcance: ponta a 0,9 m na frente → **IKInalcancavel**: posição a 0.905 m do ombro; o alcance máximo é 0.755 m
- Dentro do alcance, mas orientação impossível: ferramenta para baixo a 35 cm de altura sobre a centrífuga → **IKNaoConvergiu**: nenhuma solução dentro dos limites das juntas (orientação impossível para o robô ou junta no limite)
- Pose gerada com o punho 2 (J5) em 100°, fora do limite de ±77° → **IKNaoConvergiu**: nenhuma solução dentro dos limites das juntas (orientação impossível para o robô ou junta no limite)

No segundo caso a pose existe matematicamente (sem limites há solução, por exemplo q = (128.7, 73.0, 106.8, 90.3, -180.0, -51.3)°), mas ela exige J3 = 107°, J4 = 90°, J5 = -180°: fora dos limites.
