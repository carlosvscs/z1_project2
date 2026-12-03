"""
Figuras dos cenários (Parte D), com eixo de tempo compartilhado.

figura_tres_paineis(): a figura obrigatória de cada cenário, lida de cima para baixo:
    Painel 1 (juntas):            q_i(t) e q_ponto_i(t), com os limites tracejados
    Painel 2 (efetuador):         x, y, z desejado × medido; |v| desejada × medida; erro |e(t)|
    Painel 3 (manipulabilidade):  w(t) e σ_min(t)
    Linhas verticais cinza marcam os instantes críticos nos três painéis.

figura_comparacao(): duas execuções no mesmo gráfico (pseudoinversa × DLS no cenário 2).
Tudo vem do que foi MEDIDO no simulador (cenarios/controle_velocidade.py).
"""

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

from cinematica.z1_parametros import APELIDOS, LIMITES_USADOS_GRAUS, VEL_MAX_REAL  # noqa: E402

CORES = plt.rcParams["axes.prop_cycle"].by_key()["color"]


def instantes_criticos(dados, extras=()):
    """(t, rótulo): mínimo de σ_min e início/fim de cada trecho com limite atuando."""
    marcas = [(float(dados["t"][np.argmin(dados["sigma_min"])]), "σ_min mínimo")]
    atuando = (dados["escala"] < 0.999) | (dados["juntas_paradas"] > 0)
    if atuando.any():
        borda = np.flatnonzero(np.diff(atuando.astype(int)))
        if atuando[0]:
            marcas.append((float(dados["t"][0]), "limite atuando"))
        for b in borda:
            marcas.append((float(dados["t"][b + 1]), "limite atuando" if atuando[b + 1] else "limite liberado"))
    return marcas + list(extras)


def _marcar(axs, marcas):
    for t, rotulo in marcas:
        for ax in axs:
            ax.axvline(t, color="0.45", lw=1.0, ls=":")
        axs[0].annotate(rotulo, (t, 1.0), xycoords=("data", "axes fraction"), fontsize=7.5,
                        rotation=90, va="top", ha="right", color="0.3")


def figura_tres_paineis(dados, titulo, arquivo, marcas_extras=()):
    t = dados["t"]
    q = np.degrees(dados["q"])
    qd = np.degrees(dados["qd"])
    fig, axs = plt.subplots(6, 1, figsize=(12, 15), sharex=True,
                            gridspec_kw=dict(height_ratios=[1.2, 1.1, 1.2, 0.8, 0.8, 0.9]))

    # ---- painel 1: juntas ----
    ax = axs[0]
    for i in range(6):
        ax.plot(t, q[:, i], color=CORES[i], label=f"J{i + 1} {APELIDOS[i]}")
    y0, y1 = ax.get_ylim()
    for i in range(6):
        for lim in LIMITES_USADOS_GRAUS[i]:
            if y0 - 20 <= lim <= y1 + 20:
                ax.axhline(lim, color=CORES[i], ls="--", lw=0.9)
    ax.set_ylim(min(y0, q.min() - 5), max(y1, q.max() + 5))
    ax.set_ylabel("q (graus)")
    ax.set_title("Painel 1: juntas (medido; tracejado = limite de posição da junta de mesma cor)",
                 fontsize=10, loc="left")
    ax.legend(ncol=6, fontsize=8, loc="upper center", bbox_to_anchor=(0.5, -0.04), frameon=False)

    ax = axs[1]
    for i in range(6):
        ax.plot(t, qd[:, i], color=CORES[i])
    lim_v = np.degrees(VEL_MAX_REAL[0])
    ax.axhline(lim_v, color="k", ls="--", lw=1)
    ax.axhline(-lim_v, color="k", ls="--", lw=1, label="limite ±180°/s")
    pico = np.abs(qd).max()
    ax.set_ylim(-max(pico * 1.15, 20), max(pico * 1.15, 20))
    if pico > 0.6 * lim_v:
        ax.set_ylim(-lim_v * 1.15, lim_v * 1.15)
    ax.set_ylabel("q̇ (graus/s)")
    ax.legend(fontsize=8, loc="upper right")

    # ---- painel 2: efetuador ----
    ax = axs[2]
    for k, eixo in enumerate("xyz"):
        ax.plot(t, dados["p_d"][:, k], color=CORES[k], ls="--", lw=1.6, label=f"{eixo} desejado")
        ax.plot(t, dados["p"][:, k], color=CORES[k], lw=1.0, label=f"{eixo} medido")
    ax.set_ylabel("posição da ponta (m)")
    ax.set_title("Painel 2: efetuador (tracejado = desejado, contínuo = medido no simulador)",
                 fontsize=10, loc="left")
    ax.legend(ncol=6, fontsize=8, loc="upper center", bbox_to_anchor=(0.5, -0.04), frameon=False)

    ax = axs[3]
    ax.plot(t, np.linalg.norm(dados["v_d"], axis=1), "k--", lw=1.6, label="|v| desejada")
    ax.plot(t, np.linalg.norm(dados["v"], axis=1), color=CORES[3], lw=1.0, label="|v| medida")
    ax.set_ylabel("|v| (m/s)")
    ax.legend(fontsize=8, loc="upper right")

    ax = axs[4]
    ax.plot(t, 1000 * dados["e_pos"], color=CORES[1], label="|e| posição")
    ax.set_ylabel("erro de posição (mm)")
    ax2 = ax.twinx()
    ax2.plot(t, np.degrees(dados["e_ori"]), color=CORES[4], lw=0.9, label="erro de orientação")
    ax2.set_ylabel("erro de orientação (graus)")
    l1, r1 = ax.get_legend_handles_labels()
    l2, r2 = ax2.get_legend_handles_labels()
    ax.legend(l1 + l2, r1 + r2, fontsize=8, loc="upper right")

    # ---- painel 3: manipulabilidade ----
    ax = axs[5]
    ax.plot(t, dados["w"], color=CORES[2], label="w = |det J|")
    ax.set_ylabel("w")
    ax2 = ax.twinx()
    ax2.plot(t, dados["sigma_min"], color=CORES[5], label="σ_min")
    ax2.set_ylabel("σ_min")
    l1, r1 = ax.get_legend_handles_labels()
    l2, r2 = ax2.get_legend_handles_labels()
    ax.legend(l1 + l2, r1 + r2, fontsize=8, loc="upper right")
    ax.set_title("Painel 3: manipulabilidade", fontsize=10, loc="left")
    ax.set_xlabel("tempo (s)")

    _marcar(axs, instantes_criticos(dados, marcas_extras))
    for a in axs:
        a.grid(alpha=0.25)
    fig.suptitle(titulo, fontsize=13)
    fig.tight_layout(rect=(0, 0, 1, 0.98))
    fig.savefig(arquivo, dpi=130)
    plt.close(fig)


def figura_comparacao(execucoes, titulo, arquivo):
    """execucoes: lista de (rótulo, dados). Mesmas escalas para todas."""
    fig, axs = plt.subplots(5, 1, figsize=(12, 12), sharex=True)
    estilos = ["-", "--", "-.", ":"]
    for k, (rotulo, d) in enumerate(execucoes):
        t, ls, cor = d["t"], estilos[k % 4], CORES[k]
        axs[0].plot(t, np.degrees(np.abs(d["qd"]).max(axis=1)), ls=ls, color=cor, label=f"{rotulo}: medido")
        if "qd_bruto" in d:
            axs[0].plot(t, np.degrees(np.abs(d["qd_bruto"]).max(axis=1)), ls=ls, color=cor, lw=0.8,
                        alpha=0.45, label=f"{rotulo}: pedido por J# (antes dos limites)")
        axs[1].plot(t, 1000 * d["e_pos"], ls=ls, color=cor, label=rotulo)
        axs[2].plot(t, np.degrees(d["e_ori"]), ls=ls, color=cor, label=rotulo)
        axs[3].plot(t, d["sigma_min"], ls=ls, color=cor, label=rotulo)
        axs[4].plot(t, d["lam"], ls=ls, color=cor, label=rotulo)
    axs[0].axhline(np.degrees(VEL_MAX_REAL[0]), color="k", ls="--", lw=1, label="limite 180°/s")
    axs[0].set_ylabel("max |q̇_i| (graus/s)")
    topo = max(np.degrees(np.abs(d["qd_bruto"]).max()) for _, d in execucoes)
    axs[0].set_ylim(0, min(topo * 1.1, 800))
    axs[1].set_ylabel("erro de posição (mm)")
    axs[2].set_ylabel("erro de orientação (graus)")
    axs[3].set_ylabel("σ_min")
    axs[4].set_ylabel("λ usado")
    axs[4].set_xlabel("tempo (s)")
    for a in axs:
        a.grid(alpha=0.25)
        a.legend(fontsize=8, loc="upper right")
    fig.suptitle(titulo, fontsize=13)
    fig.tight_layout(rect=(0, 0, 1, 0.97))
    fig.savefig(arquivo, dpi=130)
    plt.close(fig)
