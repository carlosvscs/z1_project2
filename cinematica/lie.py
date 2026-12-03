"""
Ferramentas matemáticas para o produto de exponenciais (Lynch & Park, cap. 3).

Convenção de twist (eixo de parafuso): S = (omega, v), com omega primeiro.
Para uma junta de rotação com eixo unitário omega passando pelo ponto p:
    v = -omega x p
"""

import numpy as np


def antissimetrica(w):
    """[w]: matriz 3x3 tal que [w] @ x = w x x (produto vetorial)."""
    wx, wy, wz = w
    return np.array([[0.0, -wz, wy],
                     [wz, 0.0, -wx],
                     [-wy, wx, 0.0]])


def exp_rotacao(omega, theta):
    """e^([omega] theta) pela fórmula de Rodrigues (omega unitário)."""
    W = antissimetrica(omega)
    return np.eye(3) + np.sin(theta) * W + (1.0 - np.cos(theta)) * (W @ W)


def exp_twist(S, theta):
    """e^([S] theta): matriz homogênea 4x4 de um movimento de parafuso.

    Para junta de rotação (|omega| = 1):
        R = e^([omega] theta)
        p = (I theta + (1 - cos theta)[omega] + (theta - sin theta)[omega]^2) v
    """
    omega, v = np.asarray(S[:3], float), np.asarray(S[3:], float)
    W = antissimetrica(omega)
    T = np.eye(4)
    T[:3, :3] = exp_rotacao(omega, theta)
    G = np.eye(3) * theta + (1.0 - np.cos(theta)) * W + (theta - np.sin(theta)) * (W @ W)
    T[:3, 3] = G @ v
    return T


def twist_de_junta_rotativa(omega, p):
    """S = (omega, -omega x p) para uma junta de rotação."""
    omega = np.asarray(omega, float)
    return np.r_[omega, -np.cross(omega, np.asarray(p, float))]


def angulo_entre_rotacoes(R_a, R_b):
    """Ângulo (rad) da rotação R_a^T R_b: o quanto as duas orientações diferem.

    Usa atan2 em vez de arccos para não perder precisão perto de zero.
    """
    R = R_a.T @ R_b
    seno = 0.5 * np.linalg.norm([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]])
    cosseno = 0.5 * (np.trace(R) - 1.0)
    return float(np.arctan2(seno, cosseno))


def log_rotacao(R):
    """Vetor de rotação (eixo * ângulo, em rad) tal que exp([v]) = R.

    Usado como erro de orientação na cinemática inversa: se R_erro = R_d R^T, então
    girar a ferramenta com omega = log_rotacao(R_erro) leva R até R_d.
    """
    vee = np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]])
    seno = 0.5 * np.linalg.norm(vee)
    cosseno = 0.5 * (np.trace(R) - 1.0)
    theta = np.arctan2(seno, cosseno)
    if theta < 1e-9:
        return 0.5 * vee
    if np.pi - theta < 1e-6:  # perto de 180 graus: eixo pela diagonal de R
        k = int(np.argmax(np.diag(R)))
        eixo = R[:, k] + np.eye(3)[:, k]
        eixo = eixo / np.linalg.norm(eixo)
        return theta * eixo
    return theta / (2.0 * np.sin(theta)) * vee
