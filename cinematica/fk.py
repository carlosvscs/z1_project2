"""
Cinemática direta do Unitree Z1 por produto de exponenciais (referencial espacial):

    T(q) = e^([S1] q1) e^([S2] q2) ... e^([S6] q6) M

S_i: eixo de parafuso da junta i na configuração zero (z1_parametros.py).
M:   pose da ponta na configuração zero.
"""

import numpy as np

from cinematica.lie import exp_twist
from cinematica.z1_parametros import M, S_LISTA


def fkine(q):
    """Pose da ponta (matriz homogênea 4x4) para os ângulos q (6, em radianos)."""
    q = np.asarray(q, float)
    T = np.eye(4)
    for i in range(6):
        T = T @ exp_twist(S_LISTA[:, i], q[i])
    return T @ M


def fkine_cadeia(q):
    """Produtos parciais e^[S1]q1 ... e^[Si]qi, i = 0..6 (usados na jacobiana).

    Devolve uma lista com 7 matrizes 4x4: a primeira é a identidade.
    """
    q = np.asarray(q, float)
    parciais = [np.eye(4)]
    for i in range(6):
        parciais.append(parciais[-1] @ exp_twist(S_LISTA[:, i], q[i]))
    return parciais
