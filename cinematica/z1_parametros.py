"""
Parâmetros do Unitree Z1 para o produto de exponenciais (PoE), referencial espacial.

Tudo foi tirado À MÃO do simulacao/z1.xml (MuJoCo Menagerie), sem ler o modelo
do MuJoCo: assim a validação contra o simulador (testes/validar_fkine.py) é
uma comparação de verdade entre dois caminhos independentes.

Configuração zero (todas as juntas em 0): nenhum corpo do z1.xml tem rotação
própria (sem atributo quat), então todos os referenciais ficam alinhados com o
mundo e cada junta fica na origem do seu corpo. Somando os "pos" dos corpos:

  corpo   pos no z1.xml (linha)        posição da junta no mundo   eixo
  link01  0 0 0.0585      (l. 35)      ( 0.000, 0,  0.0585)        z  joint1 (l. 38)
  link02  0 0 0.045       (l. 40)      ( 0.000, 0,  0.1035)        y  joint2 (l. 43)
  link03  -0.35 0 0       (l. 48)      (-0.350, 0,  0.1035)        y  joint3 (l. 51)
  link04  0.218 0 0.057   (l. 55)      (-0.132, 0,  0.1605)        y  joint4 (l. 58)
  link05  0.07 0 0        (l. 61)      (-0.062, 0,  0.1605)        z  joint5 (l. 64)
  link06  0.0492 0 0      (l. 66)      (-0.0128, 0, 0.1605)        x  joint6 (l. 69)
  ponta   0.051 0 0 no link06          ( 0.0382, 0, 0.1605)

O robô está na origem do mundo, sobre o tampo da bancada (z = 0), então o
referencial da base coincide com o do mundo.
"""

import numpy as np

from cinematica.lie import twist_de_junta_rotativa

# (eixo omega, ponto p no eixo) de cada junta, na configuração zero
EIXOS = [
    ([0, 0, 1], [0.0, 0.0, 0.0585]),     # J1 base
    ([0, 1, 0], [0.0, 0.0, 0.1035]),     # J2 ombro
    ([0, 1, 0], [-0.35, 0.0, 0.1035]),   # J3 cotovelo
    ([0, 1, 0], [-0.132, 0.0, 0.1605]),  # J4 punho 1
    ([0, 0, 1], [-0.062, 0.0, 0.1605]),  # J5 punho 2
    ([1, 0, 0], [-0.0128, 0.0, 0.1605]), # J6 punho 3
]

# Twists espaciais S_i = (omega_i, v_i), um por coluna (6 x 6)
S_LISTA = np.array([twist_de_junta_rotativa(w, p) for w, p in EIXOS]).T

# Pose da ponta na configuração zero: sem rotação, em (0.0382, 0, 0.1605)
M = np.eye(4)
M[:3, 3] = [0.0382, 0.0, 0.1605]

APELIDOS = ["base", "ombro", "cotovelo", "punho 1", "punho 2", "punho 3"]

# Pose "home" do Menagerie (keyframe), em radianos
HOME = np.array([0.0, 0.785, -0.261, -0.523, 0.0, 0.0])

# Limites de posição (graus)
LIMITES_MODELO_GRAUS = np.array([[-150, 150], [0, 170], [-165, 0],
                                 [-87, 87], [-77, 77], [-160, 160]], float)
# Folha de dados do fabricante (unitree.com/z1)
LIMITES_REAIS_GRAUS = np.array([[-150, 150], [0, 180], [-165, 0],
                                [-80, 80], [-85, 85], [-160, 160]], float)
# Usados no controle: o mais restritivo dos dois (interseção)
LIMITES_USADOS_GRAUS = np.c_[np.maximum(LIMITES_MODELO_GRAUS[:, 0], LIMITES_REAIS_GRAUS[:, 0]),
                             np.minimum(LIMITES_MODELO_GRAUS[:, 1], LIMITES_REAIS_GRAUS[:, 1])]
LIMITES_MODELO = np.radians(LIMITES_MODELO_GRAUS)
LIMITES_USADOS = np.radians(LIMITES_USADOS_GRAUS)

# Velocidade máxima de cada junta: 180 graus/s na folha de dados
VEL_MAX_REAL = np.full(6, np.pi)  # rad/s
