# Parte C.2: singularidades do Unitree Z1

Fórmula fechada (q em rad, comprimentos do z1.xml em mm):

    det J = 7/2e7 · (57 cos q3 − 218 sen q3) · (57 sen(q2+q3) − 350 cos q2 + 218 cos(q2+q3) + 70 cos(q2+q3+q4)) · cos q5

Conferida contra o determinante numérico em 500 configurações aleatórias: maior diferença 6.2e-17.

## Famílias de singularidade

| Família | Condição | Tipo | Alcançável com os limites? | Direção que some |
|---|---|---|---|---|
| Cotovelo esticado | q3 = -165.35° | fronteira (borda externa) | **não, por 0,35°**: o limite do cotovelo é -165° | afastar a ponta do ombro (radial) |
| Cotovelo dobrado | q3 = +14.65° | fronteira (borda interna) | não: o limite é 0° (e o braço colide antes, em −1,4°) | aproximar a ponta do ombro |
| Ombro | o centro do punho (cruzamento dos eixos de J5 e J6) fica sobre o eixo de J1 (f_ombro = 0) | interna | **sim** | mover a ponta para o lado, perpendicular ao plano do braço, sem girar a ferramenta |
| Punho | q5 = ±90° (eixo de J6 paralelo ao de J4) | interna | não: limite de ±77° | uma rotação da ferramenta (J4 e J6 passam a fazer o mesmo giro) |

Quão perto os limites deixam chegar (σ_min da jacobiana 6x6):

- Pose “L” (referência, longe de singularidades): σ_min = 0.1286
- Cotovelo no limite (q3 = −165°): σ_min = 0.0007
- Punho 2 no limite (q5 = 77°): σ_min = 0.0991

## Singularidade de ombro mostrada no simulador

q = (0.0, 40.0, -47.0, 40.0, 0.0, 0.0)°, ponta em [0.084 0.    0.319] m, σ_min = 6.2e-16, colisão: nenhuma.

Direção perdida u_min = (v: [0. 1. 0.], ω: [-0.05  0.   -0.08]): quase só velocidade linear em y, perpendicular ao plano do braço (o plano xz, com q1 = 0). A junta que faria esse movimento é a base (J1), mas o centro do punho (o ponto onde os eixos de J5 e J6 se cruzam) está exatamente sobre o eixo dela: girar a base não move esse ponto, e nenhuma outra junta consegue empurrá-lo para o lado.

