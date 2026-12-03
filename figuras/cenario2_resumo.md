# Cenário 2: passagem perto da singularidade de ombro

Ponto singular: q = (0.0, 40.0, -47.0, 40.0, 0.0, 0.0)°, ponta em [0.084 0.    0.319] m. A reta vai de [0.096 0.15  0.319] a [ 0.096 -0.15   0.319] m (lateral, a direção perdida), 12 mm à frente do ponto singular, a 0.04 m/s, com a orientação fixa.

| Execução | max q̇ pedido por J# | max q̇ medido | escalonamento mínimo | erro máx. | erro de orientação máx. | erro final | σ_min mínimo | junta parada no limite? |
|---|---|---|---|---|---|---|---|---|
| pseudoinversa | 211°/s | 178°/s | 0.85 | 0.7 mm | 0.2° | 0.0 mm | 0.0083 | não |
| DLS λ_max = 0.01 | 175°/s | 172°/s | 1.00 | 4.8 mm | 0.1° | 0.0 mm | 0.0076 | não |
| DLS λ_max = 0.03 | 626°/s | 97°/s | 1.00 | 136.5 mm | 62.6° | 136.5 mm | 0.0000 | sim |

**Por que λ_max = 0,01.** No DLS, o ganho na direção quase singular é σ/(σ² + λ²), que nunca passa de 1/(2λ). Com a ponta a 4 cm/s, a velocidade de junta pedida nessa direção fica limitada a cerca de 0,04/(2·0.01) = 2 rad/s (115°/s), mais a correção K·e: abaixo dos 180°/s do motor. Foi o menor λ que manteve o pedido abaixo do limite nesta velocidade (testado: λ_max = 0,005 pediu 192°/s e 0,007 pediu 183°/s). Longe da singularidade (σ_min > 0.03) λ = 0 e o DLS vira a pseudoinversa.

**O que os números mostram.** A pseudoinversa pede mais que o motor aguenta perto da singularidade; quem a salva é o escalonamento de velocidade, que desacelera a ponta inteira. O DLS com λ bem escolhido pede menos (sem passar do limite) e paga com um erro um pouco maior durante a passagem. Com λ exagerado, o amortecimento é tão forte que a base não gira o suficiente: o robô entra na singularidade (σ_min chega a 0), onde o DLS tem ganho quase zero justamente na direção que precisava corrigir. O punho 1 vai parar na margem do limite de 80° e a ponta não consegue mais seguir a reta: o erro cresce até o fim.
