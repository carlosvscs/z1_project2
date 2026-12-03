"""
Parte C.3: manipulabilidade do Unitree Z1.

1. Mapa de w variando ombro (q2) e cotovelo (q3), com q1 = 0, q4 = 0, q5 = 30°, q6 = 0:
     - painel da esquerda: w = sqrt(det(J J^T)) = |det J| da jacobiana completa 6x6;
     - painel da direita:  w_v da parte linear J_v (3x6), a que importa para mover a ponta.
   Marcados: limites das juntas (tracejado), curvas singulares da Parte C.2, região em que
   o robô bate em algo (cinza) e as três configurações dos elipsoides.
2. Elipsoide de manipulabilidade de velocidade linear (J_v J_v^T) em três configurações:
   bem condicionada, intermediária e quase singular, desenhado sobre o robô no MuJoCo e em 3D.

Saídas: figuras/parte_c_mapa_w.png, figuras/parte_c_mapa_w.csv,
        figuras/parte_c_elipsoides.png, figuras/parte_c_elipsoides_3d.png,
        figuras/parte_c_manipulabilidade.md
Rodar (da pasta do projeto):  python testes/manipulabilidade.py      (cerca de 1 minuto)
"""

import csv
import sys
from pathlib import Path

import numpy as np

RAIZ = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(RAIZ))

from cinematica.diferencial import (Q3_COTOVELO_DOBRADO, Q3_COTOVELO_ESTICADO,  # noqa: E402
                                    fator_cotovelo, fator_ombro, fator_punho, medidas)
from cinematica.fk import fkine  # noqa: E402
from cinematica.jacobiana import jacobiana  # noqa: E402
from cinematica.z1_parametros import LIMITES_MODELO_GRAUS  # noqa: E402
from simulacao.carregar import carregar_modelo, contatos, pose_ponta_simulador  # noqa: E402

FIGURAS = RAIZ / "figuras"
Q1, Q4, Q5, Q6 = 0.0, 0.0, np.radians(30), 0.0
CONFIGS_ELIPSOIDE = {
    "bem condicionada": np.radians([0, 140, -100, 0, 30, 0]),
    "intermediária": np.radians([0, 40, -110, -60, 30, 0]),
    "quase singular (braço esticado)": np.radians([0, 80, -165, -15, 0, 0]),
}
ESCALA_ELIPSOIDE = 0.35  # metros desenhados por (m/s) de velocidade da ponta por (rad/s)


def mapa():
    q2s = np.radians(np.linspace(-10, 180, 191))
    q3s = np.radians(np.linspace(-180, 20, 201))
    W = np.zeros((len(q3s), len(q2s)))
    Wv = np.zeros_like(W)
    for a, q3 in enumerate(q3s):
        for b, q2 in enumerate(q2s):
            q = np.array([Q1, q2, q3, Q4, Q5, Q6])
            J = jacobiana(q)
            W[a, b] = abs(np.linalg.det(J))
            Wv[a, b] = medidas(J[:3])[1]
    return q2s, q3s, W, Wv


def mascara_colisao(modelo, dados):
    q2s = np.radians(np.linspace(-10, 180, 64))
    q3s = np.radians(np.linspace(-180, 20, 67))
    C = np.zeros((len(q3s), len(q2s)))
    for a, q3 in enumerate(q3s):
        for b, q2 in enumerate(q2s):
            C[a, b] = 1.0 if contatos(modelo, dados, [Q1, q2, q3, Q4, Q5, Q6]) else 0.0
    return q2s, q3s, C


def main():
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    FIGURAS.mkdir(exist_ok=True)
    modelo, dados = carregar_modelo()
    q2s, q3s, W, Wv = mapa()
    c2, c3, C = mascara_colisao(modelo, dados)

    with open(FIGURAS / "parte_c_mapa_w.csv", "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(["q2_graus", "q3_graus", "w_6x6", "w_v_3x6"])
        for a, q3 in enumerate(q3s):
            for b, q2 in enumerate(q2s):
                w.writerow([f"{np.degrees(q2):.1f}", f"{np.degrees(q3):.1f}", f"{W[a, b]:.4e}", f"{Wv[a, b]:.4e}"])

    G2, G3 = np.meshgrid(np.degrees(q2s), np.degrees(q3s))
    FO = np.array([[fator_ombro([Q1, q2, q3, Q4, Q5, Q6]) for q2 in q2s] for q3 in q3s])
    lim = LIMITES_MODELO_GRAUS
    fig, axs = plt.subplots(1, 2, figsize=(15, 6.2), sharey=True)
    for ax, Z, titulo, rotulo in [(axs[0], W, "w = |det J| (jacobiana completa 6x6)", "w"),
                                  (axs[1], Wv, "w_v (só velocidade linear da ponta, J_v 3x6)", "w_v")]:
        im = ax.pcolormesh(G2, G3, Z, shading="auto", cmap="viridis")
        fig.colorbar(im, ax=ax, label=rotulo)
        ax.contourf(np.degrees(c2), np.degrees(c3), C, levels=[0.5, 1.5], colors=["#bbbbbb"], alpha=0.55)
        ax.contour(G2, G3, FO, levels=[0], colors="r", linewidths=1.6)
        for q3s_ in (Q3_COTOVELO_ESTICADO, Q3_COTOVELO_DOBRADO):
            ax.axhline(np.degrees(q3s_), color="orange", lw=1.6)
        ax.plot([lim[1, 0], lim[1, 1], lim[1, 1], lim[1, 0], lim[1, 0]],
                [lim[2, 0], lim[2, 0], lim[2, 1], lim[2, 1], lim[2, 0]], "--", color="cyan", lw=1.5)
        for nome, q in CONFIGS_ELIPSOIDE.items():
            ax.plot(np.degrees(q[1]), np.degrees(q[2]), "*", ms=14, mec="k", mfc="yellow")
        ax.set_xlabel("q2, ombro (graus)")
        ax.set_title(titulo)
    axs[0].set_ylabel("q3, cotovelo (graus)")
    from matplotlib.lines import Line2D
    from matplotlib.patches import Patch
    legenda = [Line2D([], [], color="r", lw=1.6, label="singular: ombro (centro do punho sobre o eixo J1)"),
               Line2D([], [], color="orange", lw=1.6, label="singular: cotovelo (−165,35° e +14,65°)"),
               Line2D([], [], color="cyan", ls="--", lw=1.5, label="limites das juntas"),
               Patch(color="#bbbbbb", alpha=0.55, label="robô bate em algo"),
               Line2D([], [], marker="*", ls="", ms=12, mec="k", mfc="yellow", label="q2, q3 dos elipsoides (q4, q5 podem diferir)")]
    fig.legend(handles=legenda, loc="lower center", ncol=5, fontsize=9, framealpha=0.9)
    for ax in axs:
        ax.set_facecolor("#333333")
    fig.suptitle("Parte C.3: mapa de manipulabilidade (q1 = 0, q4 = 0, q5 = 30°, q6 = 0)")
    fig.tight_layout(rect=(0, 0.07, 1, 0.95))
    fig.savefig(FIGURAS / "parte_c_mapa_w.png", dpi=140)
    plt.close(fig)

    # ---------- elipsoides ----------
    md = ["# Parte C.3: manipulabilidade", "",
          "Elipsoide de velocidade linear: eixos = vetores singulares à esquerda de J_v, semi-eixos = "
          "valores singulares σ_i (m/s por rad/s de velocidade de junta).", "",
          "| Configuração | q (graus) | σ de J_v (m/rad) | w_v | κ_v | σ_min de J (6x6) |",
          "|---|---|---|---|---|---|"]
    dados_el = []
    for nome, q in CONFIGS_ELIPSOIDE.items():
        J = jacobiana(q)
        U, s, _ = np.linalg.svd(J[:3])
        _, wv, kv, _ = medidas(J[:3])
        smin6 = medidas(J)[3]
        dados_el.append((nome, q, U, s, wv, kv))
        md.append(f"| {nome} | ({', '.join(f'{v:.0f}' for v in np.degrees(q))}) | "
                  f"({', '.join(f'{v:.3f}' for v in s)}) | {wv:.4f} | {kv:.1f} | {smin6:.4f} |")
    md += ["", "Leitura: quanto mais “redondo” o elipsoide, mais o robô consegue mover a ponta igualmente "
               "em qualquer direção. Perto da singularidade de cotovelo ele achata: com o braço esticado, "
               "a ponta quase não consegue se afastar do ombro."]
    (FIGURAS / "parte_c_manipulabilidade.md").write_text("\n".join(md) + "\n", encoding="utf-8")
    print("\n".join(md))

    # sobre o robô, no MuJoCo
    try:
        import mujoco
        from simulacao.render import camera_livre
        fig, axs = plt.subplots(1, 3, figsize=(17, 5.6))
        for ax, (nome, q, U, s, wv, kv) in zip(axs, dados_el):
            pose_ponta_simulador(modelo, dados, q)
            r = mujoco.Renderer(modelo, height=480, width=560)
            r.update_scene(dados, camera=camera_livre(lookat=(0.1, 0.0, 0.4), distancia=1.45,
                                                      azimute=125, elevacao=-10))
            g = r.scene.geoms[r.scene.ngeom]
            R = U.copy()
            if np.linalg.det(R) < 0:
                R[:, 2] *= -1
            mujoco.mjv_initGeom(g, mujoco.mjtGeom.mjGEOM_ELLIPSOID,
                                np.maximum(ESCALA_ELIPSOIDE * s, 0.003), fkine(q)[:3, 3],
                                R.ravel(), np.array([1.0, 0.45, 0.0, 0.55]))
            r.scene.ngeom += 1
            ax.imshow(r.render())
            r.close()
            ax.set_axis_off()
            ax.set_title(f"{nome}\nσ = ({', '.join(f'{v:.3f}' for v in s)}) m/rad,  w_v = {wv:.4f},  κ = {kv:.0f}",
                         fontsize=10)
        fig.suptitle(f"Parte C.3: elipsoides de velocidade linear na ponta (mesma escala: "
                     f"{ESCALA_ELIPSOIDE} m de desenho por m/rad)")
        fig.tight_layout(rect=(0, 0, 1, 0.93))
        fig.savefig(FIGURAS / "parte_c_elipsoides.png", dpi=130)
        plt.close(fig)
    except Exception as erro:
        print(f"(imagens no simulador não geradas: {erro})")

    # em 3D, mesma escala
    fig = plt.figure(figsize=(16, 5.5))
    u = np.linspace(0, 2 * np.pi, 40)
    v = np.linspace(0, np.pi, 20)
    esfera = np.stack([np.outer(np.cos(u), np.sin(v)), np.outer(np.sin(u), np.sin(v)),
                       np.outer(np.ones_like(u), np.cos(v))])
    lim3 = max(d[3][0] for d in dados_el) * 1.05
    for k, (nome, q, U, s, wv, kv) in enumerate(dados_el):
        ax = fig.add_subplot(1, 3, k + 1, projection="3d")
        pts = np.einsum("ij,jkl->ikl", U @ np.diag(s), esfera)
        ax.plot_surface(pts[0], pts[1], pts[2], color="#ff7f0e", alpha=0.6, linewidth=0)
        for i in range(3):
            ax.plot(*np.c_[-s[i] * U[:, i], s[i] * U[:, i]], color="k", lw=1)
        ax.set_xlim(-lim3, lim3); ax.set_ylim(-lim3, lim3); ax.set_zlim(-lim3, lim3)
        ax.set_box_aspect((1, 1, 1))
        ax.set_xlabel("v_x (m/rad)"); ax.set_ylabel("v_y (m/rad)"); ax.set_zlabel("v_z (m/rad)")
        ax.set_title(f"{nome}\nσ_min = {s[-1]:.4f}, κ = {kv:.0f}", fontsize=10)
    fig.suptitle("Elipsoides de velocidade linear (mesma escala nos três)")
    fig.tight_layout()
    fig.savefig(FIGURAS / "parte_c_elipsoides_3d.png", dpi=130)
    plt.close(fig)
    print(f"\nArquivos salvos em {FIGURAS}")


if __name__ == "__main__":
    main()
