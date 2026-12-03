"""
Cinemática inversa numérica do Unitree Z1 (pose completa: posição + orientação).

Método: mínimos quadrados amortecidos (DLS) iterativo pela jacobiana geométrica.
A cada iteração:
    e   = [ p_d - p ;  log(R_d R^T) ]          erro de posição (m) e de orientação (rad)
    dq  = J^T (J J^T + lambda^2 I)^-1 e         passo DLS
    q   = satura(q + dq, limites)               nunca sai dos limites das juntas
    lambda diminui quando o passo melhora o erro e aumenta quando piora
até |e_pos| < 1 micrômetro e |e_ori| < 1e-6 rad, ou desistir.

Por que numérica: o punho do Z1 não é esférico (os eixos J4 e J5 estão 7 cm afastados),
então não existe o desacoplamento posição/orientação que dá a solução fechada clássica.

Múltiplas soluções: a mesma pose pode ser alcançada com o "braço" e o "punho" em arranjos
diferentes. ikine_todas() roda a busca a partir de várias configurações iniciais e guarda
as soluções distintas. escolher_solucao() pega a mais próxima da configuração atual do
robô (menor movimento das juntas), descartando as que batem em algo, se for informado.

Falhas NUNCA passam em silêncio:
    IKInalcancavel   a posição pedida está fora do alcance do robô
    IKNaoConvergiu   nenhuma busca chegou à pose dentro dos limites das juntas
"""

from dataclasses import dataclass

import numpy as np

from cinematica.fk import fkine
from cinematica.jacobiana import jacobiana
from cinematica.lie import log_rotacao
from cinematica.z1_parametros import HOME, LIMITES_MODELO

TOL_POS = 1e-6       # m
TOL_ORI = 1e-6       # rad
MAX_ITER = 300
LAMBDA = 0.01        # amortecimento do passo DLS
ALFA = 1.0           # fração do passo aplicada

# Alcance: o ombro (eixo da junta 2) fica fixo em (0, 0, 0,1035) qualquer que seja q1.
# Distância máxima ombro-ponta medida no modelo: 0,745 m (Projeto 1). Margem de 1 cm.
OMBRO = np.array([0.0, 0.0, 0.1035])
ALCANCE_MAX = 0.755


class IKInalcancavel(ValueError):
    """A pose pedida está fora do espaço de trabalho."""


class IKNaoConvergiu(RuntimeError):
    """A busca não chegou à pose (singularidade, limite de junta ou orientação impossível)."""


@dataclass
class ResultadoIK:
    q: np.ndarray
    sucesso: bool
    iteracoes: int
    erro_pos: float      # m
    erro_ori: float      # rad
    motivo: str = ""


def erro_pose(T_d, T):
    """Vetor de erro 6x1: [posição; orientação], no referencial da base."""
    e_pos = T_d[:3, 3] - T[:3, 3]
    e_ori = log_rotacao(T_d[:3, :3] @ T[:3, :3].T)
    return np.r_[e_pos, e_ori]


def ikine_uma(T_d, q_inicial, limites=LIMITES_MODELO, max_iter=MAX_ITER):
    """Uma busca DLS a partir de q_inicial. Não lança exceção: devolve ResultadoIK.

    O amortecimento lambda é ajustado a cada iteração (estilo Levenberg-Marquardt):
    se o passo diminuiu o erro, ele é aceito e lambda diminui (passo mais ousado, perto
    de Newton-Raphson); se aumentou, o passo é descartado e lambda aumenta (passo mais
    curto e mais seguro, como perto de uma singularidade).
    """
    q = np.clip(np.asarray(q_inicial, float), limites[:, 0], limites[:, 1])
    e = erro_pose(T_d, fkine(q))
    lam = LAMBDA
    for k in range(1, max_iter + 1):
        if np.linalg.norm(e[:3]) < TOL_POS and np.linalg.norm(e[3:]) < TOL_ORI:
            return ResultadoIK(q, True, k - 1, np.linalg.norm(e[:3]), np.linalg.norm(e[3:]))
        J = jacobiana(q)
        dq = J.T @ np.linalg.solve(J @ J.T + lam**2 * np.eye(6), e)
        q_novo = np.clip(q + ALFA * dq, limites[:, 0], limites[:, 1])
        e_novo = erro_pose(T_d, fkine(q_novo))
        if np.linalg.norm(e_novo) < np.linalg.norm(e):
            q, e = q_novo, e_novo
            lam = max(lam / 3.0, 1e-6)
        else:
            lam = min(lam * 5.0, 10.0)
            if lam >= 10.0:  # preso: não há passo que melhore (limite de junta ou mínimo local)
                break
    ok = np.linalg.norm(e[:3]) < TOL_POS and np.linalg.norm(e[3:]) < TOL_ORI
    return ResultadoIK(q, ok, k, np.linalg.norm(e[:3]), np.linalg.norm(e[3:]),
                       "" if ok else "não convergiu dentro dos limites")


def sementes(limites=LIMITES_MODELO, n_aleatorias=24, seed=0):
    """Configurações iniciais para a busca: home, variações típicas e algumas aleatórias."""
    lista = [HOME.copy()]
    for q1 in np.radians([-120, -60, 0, 60, 120]):
        for (q2, q3) in np.radians([(45, -60), (110, -100), (150, -30), (20, -150)]):
            for q5 in np.radians([-50, 50]):
                lista.append(np.array([q1, q2, q3, 0.0, q5, 0.0]))
    rng = np.random.default_rng(seed)
    for _ in range(n_aleatorias):
        lista.append(rng.uniform(limites[:, 0], limites[:, 1]))
    return lista


def checar_alcance(T_d):
    distancia = np.linalg.norm(T_d[:3, 3] - OMBRO)
    if distancia > ALCANCE_MAX:
        raise IKInalcancavel(f"posição a {distancia:.3f} m do ombro; o alcance máximo é "
                             f"{ALCANCE_MAX:.3f} m")


def ikine_todas(T_d, limites=LIMITES_MODELO, extras=(), tolerancia_distintas=1e-3):
    """Todas as soluções distintas encontradas a partir das sementes.

    Lança IKInalcancavel se a posição estiver fora do alcance. Pode devolver lista vazia
    (pose dentro do alcance, mas impossível com os limites de junta).
    """
    checar_alcance(T_d)
    solucoes = []
    for q0 in list(extras) + sementes(limites):
        r = ikine_uma(T_d, q0, limites)
        if r.sucesso and not any(np.max(np.abs(r.q - s.q)) < tolerancia_distintas for s in solucoes):
            solucoes.append(r)
    return solucoes


def escolher_solucao(solucoes, q_atual, colide=None):
    """A solução mais próxima de q_atual (menor movimento), ignorando as que colidem.

    colide: função opcional q -> bool (por exemplo, checando contatos no MuJoCo).
    """
    validas = [s for s in solucoes if colide is None or not colide(s.q)]
    if not validas:
        raise IKNaoConvergiu("todas as soluções encontradas colidem com a cena")
    return min(validas, key=lambda s: np.linalg.norm(s.q - q_atual))


def ikine(T_d, q_atual=None, limites=LIMITES_MODELO, colide=None):
    """Cinemática inversa: q (6, rad) que leva a ponta à pose T_d (4x4).

    1. Tenta primeiro a partir de q_atual (rápido, e já dá a solução mais próxima).
    2. Se não convergir, procura todas as soluções e escolhe a mais próxima.
    Lança IKInalcancavel ou IKNaoConvergiu em vez de devolver um q errado.
    """
    q_atual = HOME.copy() if q_atual is None else np.asarray(q_atual, float)
    checar_alcance(T_d)
    r = ikine_uma(T_d, q_atual, limites)
    if r.sucesso and (colide is None or not colide(r.q)):
        return r
    solucoes = ikine_todas(T_d, limites, extras=[q_atual])
    if not solucoes:
        raise IKNaoConvergiu("nenhuma solução dentro dos limites das juntas "
                             "(orientação impossível para o robô ou junta no limite)")
    return escolher_solucao(solucoes, q_atual, colide)
