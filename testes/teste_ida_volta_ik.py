"""
Parte B: teste de ida e volta da cinemática inversa.

Sorteia N configurações válidas q_i (dentro dos limites do modelo), calcula
T_i = fkine(q_i) e confere se fkine(ikine(T_i)) = T_i.

Dois modos, para mostrar o efeito da estratégia:
  - "uma busca": só a partir de home (como um Newton-Raphson simples)
  - "ikine":     a função completa (tenta de home; se falhar, várias sementes)

Reporta: taxa de sucesso, erro máximo de posição e de orientação, iterações médias e em
quantos casos a IK devolveu a MESMA configuração sorteada (nos outros, achou a outra
solução válida para a mesma pose).

Saídas: figuras/parte_b_ida_volta.csv, figuras/parte_b_tabela.md, figuras/parte_b_ida_volta.png
Rodar (da pasta do projeto):  python testes/teste_ida_volta_ik.py      (leva de 20 a 25 minutos)
"""

import csv
import sys
import time
from pathlib import Path

import numpy as np

RAIZ = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(RAIZ))

from cinematica.fk import fkine  # noqa: E402
from cinematica.ik import IKInalcancavel, IKNaoConvergiu, ikine, ikine_uma  # noqa: E402
from cinematica.lie import angulo_entre_rotacoes  # noqa: E402
from cinematica.z1_parametros import HOME, LIMITES_MODELO  # noqa: E402

N = 150
FIGURAS = RAIZ / "figuras"


def erros(T_a, T_b):
    return (1000 * np.linalg.norm(T_a[:3, 3] - T_b[:3, 3]),
            np.degrees(angulo_entre_rotacoes(T_a[:3, :3], T_b[:3, :3])))


def main():
    FIGURAS.mkdir(exist_ok=True)
    rng = np.random.default_rng(42)
    amostras = [rng.uniform(LIMITES_MODELO[:, 0], LIMITES_MODELO[:, 1]) for _ in range(N)]
    linhas = []
    t0 = time.time()
    for i, q_i in enumerate(amostras):
        T_i = fkine(q_i)
        # modo 1: uma busca a partir de home
        r1 = ikine_uma(T_i, HOME)
        e1 = erros(fkine(r1.q), T_i)
        # modo 2: ikine completa
        try:
            r2 = ikine(T_i, q_atual=HOME)
            ok2, it2, e2, motivo = True, r2.iteracoes, erros(fkine(r2.q), T_i), ""
            mesma = bool(np.max(np.abs(r2.q - q_i)) < 1e-4)
        except (IKInalcancavel, IKNaoConvergiu) as erro:
            ok2, it2, e2, motivo, mesma = False, 0, (np.nan, np.nan), str(erro), False
        linhas.append(dict(i=i, q=np.degrees(q_i), ok1=r1.sucesso, it1=r1.iteracoes, e1=e1,
                           ok2=ok2, it2=it2, e2=e2, mesma=mesma, motivo=motivo))
        if (i + 1) % 25 == 0:
            print(f"  {i + 1}/{N} amostras ({time.time() - t0:.0f} s)")

    ok1 = [l for l in linhas if l["ok1"]]
    ok2 = [l for l in linhas if l["ok2"]]
    res = {
        "uma busca (de home)": (len(ok1) / N, max(l["e1"][0] for l in ok1),
                                max(l["e1"][1] for l in ok1), np.mean([l["it1"] for l in ok1])),
        "ikine (com sementes)": (len(ok2) / N, max(l["e2"][0] for l in ok2),
                                 max(l["e2"][1] for l in ok2), np.mean([l["it2"] for l in ok2])),
    }
    mesmas = sum(l["mesma"] for l in ok2)

    with open(FIGURAS / "parte_b_ida_volta.csv", "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(["amostra"] + [f"q{k + 1}_graus" for k in range(6)]
                   + ["sucesso_uma_busca", "iter_uma_busca", "sucesso_ikine", "iter_ikine",
                      "erro_pos_mm", "erro_ori_graus", "mesma_configuracao", "motivo_falha"])
        for l in linhas:
            w.writerow([l["i"]] + [f"{v:.3f}" for v in l["q"]]
                       + [l["ok1"], l["it1"], l["ok2"], l["it2"],
                          f"{l['e2'][0]:.3e}", f"{l['e2'][1]:.3e}", l["mesma"], l["motivo"]])

    tab = [f"Teste de ida e volta com N = {N} configurações sorteadas dentro dos limites.", "",
           "| Modo | Sucesso | Erro máx. posição (mm) | Erro máx. orientação (°) | Iterações médias (da busca que convergiu) |",
           "|---|---|---|---|---|"]
    for nome, (taxa, ep, eo, it) in res.items():
        tab.append(f"| {nome} | {100 * taxa:.1f}% | {ep:.2e} | {eo:.2e} | {it:.1f} |")
    tab += ["", f"Nos {len(ok2)} sucessos da ikine, {mesmas} devolveram a mesma configuração sorteada e "
                f"{len(ok2) - mesmas} devolveram outra configuração que leva à mesma pose."]
    (FIGURAS / "parte_b_tabela.md").write_text("\n".join(tab) + "\n", encoding="utf-8")
    print("\n" + "\n".join(tab))

    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    fig, ax = plt.subplots(1, 2, figsize=(12, 4.5))
    it1 = [l["it1"] for l in linhas]
    it2 = [l["it2"] for l in ok2]
    bins = np.arange(0, max(it1 + it2) + 10, 10)
    ax[0].hist(it1, bins=bins, alpha=0.6, label=f"uma busca de home ({100 * res['uma busca (de home)'][0]:.0f}% sucesso)")
    ax[0].hist(it2, bins=bins, alpha=0.6, label=f"ikine com sementes ({100 * res['ikine (com sementes)'][0]:.0f}% sucesso)")
    ax[0].set_xlabel("iterações até convergir"); ax[0].set_ylabel("número de amostras")
    ax[0].set_title("Iterações"); ax[0].legend()
    piso = 1e-14
    ax[1].scatter([max(l["e2"][0], piso) for l in ok2], [max(l["e2"][1], piso) for l in ok2], s=12)
    ax[1].set_xscale("log"); ax[1].set_yscale("log")
    ax[1].set_xlabel("erro de posição (mm)"); ax[1].set_ylabel("erro de orientação (graus)")
    ax[1].set_title("Erro de fkine(ikine(T)) em relação a T")
    fig.suptitle(f"Parte B: teste de ida e volta da cinemática inversa (N = {N})")
    fig.tight_layout()
    fig.savefig(FIGURAS / "parte_b_ida_volta.png", dpi=150)
    print(f"\nArquivos salvos em {FIGURAS} ({time.time() - t0:.0f} s no total)")


if __name__ == "__main__":
    main()
