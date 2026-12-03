"""
Parte C.1: validação da jacobiana geométrica.

Em 20 configurações (home + 19 aleatórias), compara J(q) de cinematica/jacobiana.py com:
  1. diferenças finitas centrais da fkine:
       coluna i, parte linear:   (p(q + h e_i) - p(q - h e_i)) / 2h
       coluna i, parte angular:  log(R(q + h e_i) R(q - h e_i)^T) / 2h
  2. a jacobiana que o próprio MuJoCo calcula para o site da ponta (mj_jacSite).

Saídas: figuras/parte_c_jacobiana.csv e figuras/parte_c_jacobiana.md
Rodar (da pasta do projeto):  python testes/teste_jacobiana.py
"""

import csv
import sys
from pathlib import Path

import mujoco
import numpy as np

RAIZ = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(RAIZ))

from cinematica.fk import fkine  # noqa: E402
from cinematica.jacobiana import jacobiana  # noqa: E402
from cinematica.lie import log_rotacao  # noqa: E402
from cinematica.z1_parametros import HOME, LIMITES_MODELO  # noqa: E402
from simulacao.carregar import carregar_modelo, indices_juntas  # noqa: E402

H = 1e-6
FIGURAS = RAIZ / "figuras"


def jacobiana_diferencas_finitas(q, h=H):
    J = np.zeros((6, 6))
    for i in range(6):
        dq = np.zeros(6)
        dq[i] = h
        T_mais, T_menos = fkine(q + dq), fkine(q - dq)
        J[:3, i] = (T_mais[:3, 3] - T_menos[:3, 3]) / (2 * h)
        J[3:, i] = log_rotacao(T_mais[:3, :3] @ T_menos[:3, :3].T) / (2 * h)
    return J


def jacobiana_mujoco(modelo, dados, q):
    dados.qpos[indices_juntas(modelo)] = q
    mujoco.mj_forward(modelo, dados)
    jacp, jacr = np.zeros((3, modelo.nv)), np.zeros((3, modelo.nv))
    mujoco.mj_jacSite(modelo, dados, jacp, jacr, modelo.site("ponta").id)
    colunas = [modelo.joint(n).dofadr[0] for n in
               ["joint1", "joint2", "joint3", "joint4", "joint5", "joint6"]]
    return np.r_[jacp[:, colunas], jacr[:, colunas]]


def main():
    FIGURAS.mkdir(exist_ok=True)
    modelo, dados = carregar_modelo()
    rng = np.random.default_rng(3)
    configs = [("home", HOME)] + [(f"aleatória {k + 1}", rng.uniform(LIMITES_MODELO[:, 0],
                                                                      LIMITES_MODELO[:, 1]))
                                  for k in range(19)]
    linhas = []
    for nome, q in configs:
        J = jacobiana(q)
        d_fd = np.abs(J - jacobiana_diferencas_finitas(q)).max()
        d_mj = np.abs(J - jacobiana_mujoco(modelo, dados, q)).max()
        linhas.append((nome, np.degrees(q), d_fd, d_mj))

    with open(FIGURAS / "parte_c_jacobiana.csv", "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(["configuracao"] + [f"q{i + 1}_graus" for i in range(6)]
                   + ["max_dif_diferencas_finitas", "max_dif_mujoco"])
        for nome, qg, a, b in linhas:
            w.writerow([nome] + [f"{v:.3f}" for v in qg] + [f"{a:.3e}", f"{b:.3e}"])

    max_fd = max(l[2] for l in linhas)
    max_mj = max(l[3] for l in linhas)
    md = ["Jacobiana geométrica 6x6, referencial da base, linhas [v da ponta; ω].", "",
          "| Comparação | Maior diferença em 20 configurações |", "|---|---|",
          f"| Diferenças finitas centrais da fkine (h = 1e-6 rad) | {max_fd:.2e} |",
          f"| mj_jacSite do MuJoCo (site da ponta) | {max_mj:.2e} |", "",
          "Unidades: m/rad nas 3 primeiras linhas e rad/rad nas 3 últimas. A diferença para as "
          "diferenças finitas é o erro de truncamento e arredondamento da aproximação numérica."]
    (FIGURAS / "parte_c_jacobiana.md").write_text("\n".join(md) + "\n", encoding="utf-8")

    print(f"{'configuração':14s} {'dif. finitas':>13s} {'MuJoCo':>10s}")
    for nome, _, a, b in linhas:
        print(f"{nome:14s} {a:13.2e} {b:10.2e}")
    print(f"\nMaior diferença: {max_fd:.2e} (diferenças finitas), {max_mj:.2e} (MuJoCo)")


if __name__ == "__main__":
    main()
