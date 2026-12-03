"""
Jacobiana geométrica do Unitree Z1 (6 x 6), no referencial da base (= mundo).

    [v; omega] = J(q) q_ponto

v:     velocidade linear da PONTA (não da origem do link06), em m/s
omega: velocidade angular da ferramenta, em rad/s
Ordem das linhas: v primeiro, depois omega (mesma convenção da aula e do mj_jac).

Coluna i (junta de rotação), com tudo no referencial da base:
    z_i = eixo da junta i na configuração atual
    o_i = um ponto desse eixo na configuração atual
    coluna = [ z_i x (p_ponta - o_i) ;  z_i ]

O eixo e o ponto da junta i na configuração atual saem do PoE: eles são o eixo e o ponto
da configuração zero, movidos pelo produto e^[S1]q1 ... e^[S(i-1)]q(i-1).
"""

import numpy as np

from cinematica.fk import fkine_cadeia
from cinematica.z1_parametros import EIXOS, M


def jacobiana(q):
    """Jacobiana geométrica 6x6 [Jv; Jw] no referencial da base."""
    parciais = fkine_cadeia(q)
    p_ponta = (parciais[6] @ M)[:3, 3]
    J = np.zeros((6, 6))
    for i, (omega0, p0) in enumerate(EIXOS):
        T = parciais[i]  # movimento causado pelas juntas anteriores à i
        z = T[:3, :3] @ np.asarray(omega0, float)
        o = T[:3, :3] @ np.asarray(p0, float) + T[:3, 3]
        J[:3, i] = np.cross(z, p_ponta - o)
        J[3:, i] = z
    return J
