"""
Cinemática diferencial do Unitree Z1: singularidades e manipulabilidade.

Determinante da jacobiana (calculado com sympy em testes/analise_singularidades.py e
conferido numericamente lá):

    det J(q) = 7/2e7 · f_cotovelo(q3) · f_ombro(q2, q3, q4) · cos(q5)

    f_cotovelo = 57 cos(q3) - 218 sin(q3)
    f_ombro    = 57 sin(q2+q3) - 350 cos(q2) + 218 cos(q2+q3) + 70 cos(q2+q3+q4)

Os números são os comprimentos do z1.xml em milímetros: 350 = braço (link03),
218 e 57 = antebraço (link04, em x e em z), 70 = distância entre J4 e J5 (link05).
det J não depende de q1 (girar o robô inteiro) nem de q6 (girar a ferramenta no próprio eixo).

Cada fator zero é uma família de singularidades:
    f_cotovelo = 0  ->  q3 = -165,35° (braço esticado) ou q3 = +14,65° (braço dobrado)
    f_ombro    = 0  ->  o ponto onde os eixos de J5 e J6 se cruzam ("centro do punho") fica
                        sobre o eixo da base (J1): f_ombro é a distância desse ponto ao eixo, em mm
    cos(q5)    = 0  ->  q5 = ±90°: eixo de J6 paralelo ao de J4
"""

import numpy as np

Q3_COTOVELO_ESTICADO = np.arctan2(-57.0, -218.0)   # -165,35°
Q3_COTOVELO_DOBRADO = np.arctan2(57.0, 218.0)      # +14,65°


def fator_cotovelo(q):
    return 57 * np.cos(q[2]) - 218 * np.sin(q[2])


def fator_ombro(q):
    q2, q3, q4 = q[1], q[2], q[3]
    return (57 * np.sin(q2 + q3) - 350 * np.cos(q2) + 218 * np.cos(q2 + q3)
            + 70 * np.cos(q2 + q3 + q4))


def fator_punho(q):
    return np.cos(q[4])


def det_jacobiana_formula(q):
    """det J pela fórmula fechada (para conferir contra o determinante numérico)."""
    return 7 / 2e7 * fator_cotovelo(q) * fator_ombro(q) * fator_punho(q)


def medidas(J):
    """Valores singulares, manipulabilidade de Yoshikawa, n. de condição e sigma_min.

    w = sqrt(det(J J^T)) = produto dos valores singulares.
    """
    s = np.linalg.svd(J, compute_uv=False)
    w = float(np.prod(s))
    kappa = float(s[0] / s[-1]) if s[-1] > 1e-12 else np.inf
    return s, w, kappa, float(s[-1])


def direcao_perdida(J):
    """u_min: a direção de velocidade da ferramenta mais "cara" (some na singularidade)."""
    U, s, _ = np.linalg.svd(J)
    return U[:, -1], float(s[-1])


def pinv_svd(J, lam=0.0):
    """J* = V diag(s / (s^2 + lam^2)) U^T.  lam = 0 é a pseudoinversa pura (como na aula)."""
    U, s, Vt = np.linalg.svd(J, full_matrices=False)
    ganho = s / (s**2 + lam**2) if lam > 0 else np.where(s > 1e-9, 1.0 / s, 0.0)
    return Vt.T @ np.diag(ganho) @ U.T


def lambda_adaptativo(sigma_min, alerta, lam_max):
    """Zero longe da singularidade; cresce suave até lam_max dentro da zona de alerta."""
    if sigma_min >= alerta:
        return 0.0
    return lam_max * np.sqrt(1.0 - (sigma_min / alerta) ** 2)
