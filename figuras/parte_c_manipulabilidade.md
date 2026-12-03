# Parte C.3: manipulabilidade

Elipsoide de velocidade linear: eixos = vetores singulares à esquerda de J_v, semi-eixos = valores singulares σ_i (m/s por rad/s de velocidade de junta).

| Configuração | q (graus) | σ de J_v (m/rad) | w_v | κ_v | σ_min de J (6x6) |
|---|---|---|---|---|---|
| bem condicionada | (0, 140, -100, 0, 30, 0) | (0.692, 0.601, 0.206) | 0.0856 | 3.4 | 0.1141 |
| intermediária | (0, 40, -110, -60, 30, 0) | (0.766, 0.360, 0.112) | 0.0309 | 6.8 | 0.1014 |
| quase singular (braço esticado) | (0, 80, -165, -15, 0, 0) | (0.861, 0.163, 0.001) | 0.0001 | 1278.6 | 0.0007 |

Leitura: quanto mais “redondo” o elipsoide, mais o robô consegue mover a ponta igualmente em qualquer direção. Perto da singularidade de cotovelo ele achata: com o braço esticado, a ponta quase não consegue se afastar do ombro.
