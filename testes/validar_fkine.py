"""
Parte A: validação da cinemática direta contra o simulador.

Para cada configuração de teste:
  - T_calc = fkine(q)                      (nosso código, PoE)
  - T_sim  = pose do site "ponta" no MuJoCo (mj_forward)
  - erro de posição    = |p_calc - p_sim|            (mm)
  - erro de orientação = ângulo de R_calc^T R_sim    (graus)

Configurações: home, cada junta no mínimo e no máximo (as outras em home) e
cinco aleatórias dentro dos limites do modelo. Total: 18.

Saídas em figuras/:
  parte_a_validacao_fk.csv     dados completos
  parte_a_tabela.md            tabela pronta para o relatório
  parte_a_erros.png            gráfico dos erros
  parte_a_configuracoes.png    4 configurações renderizadas, com os eixos
                               calculados pela fkine desenhados na ponta

Rodar (da pasta do projeto):  python testes/validar_fkine.py
"""

import csv
import sys
from pathlib import Path

import numpy as np

RAIZ = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(RAIZ))

from cinematica.fk import fkine  # noqa: E402
from cinematica.lie import angulo_entre_rotacoes  # noqa: E402
from cinematica.z1_parametros import APELIDOS, HOME, LIMITES_MODELO  # noqa: E402
from simulacao.carregar import carregar_modelo, pose_ponta_simulador  # noqa: E402

FIGURAS = RAIZ / "figuras"
LIMITE_POS_MM = 1.0
LIMITE_ORI_GRAUS = 0.5


def configuracoes_de_teste():
    configs = [("home", HOME.copy())]
    for i in range(6):
        for lado, nome_lado in ((0, "mín"), (1, "máx")):
            q = HOME.copy()
            q[i] = LIMITES_MODELO[i, lado]
            configs.append((f"J{i + 1} {APELIDOS[i]} {nome_lado}", q))
    rng = np.random.default_rng(2026)
    for k in range(5):
        q = rng.uniform(LIMITES_MODELO[:, 0], LIMITES_MODELO[:, 1])
        configs.append((f"aleatória {k + 1}", q))
    return configs


def main():
    FIGURAS.mkdir(exist_ok=True)
    modelo, dados = carregar_modelo()
    linhas = []
    for nome, q in configuracoes_de_teste():
        T_calc = fkine(q)
        T_sim = pose_ponta_simulador(modelo, dados, q)
        erro_pos_mm = 1000 * np.linalg.norm(T_calc[:3, 3] - T_sim[:3, 3])
        erro_ori_graus = np.degrees(angulo_entre_rotacoes(T_calc[:3, :3], T_sim[:3, :3]))
        linhas.append(dict(nome=nome, q_graus=np.degrees(q), p_calc=T_calc[:3, 3],
                           p_sim=T_sim[:3, 3], erro_pos_mm=erro_pos_mm,
                           erro_ori_graus=erro_ori_graus))

    # ---- CSV ----
    with open(FIGURAS / "parte_a_validacao_fk.csv", "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(["configuracao"] + [f"q{i + 1}_graus" for i in range(6)]
                   + ["x_calc", "y_calc", "z_calc", "x_sim", "y_sim", "z_sim",
                      "erro_pos_mm", "erro_ori_graus"])
        for l in linhas:
            w.writerow([l["nome"]] + [f"{v:.4f}" for v in l["q_graus"]]
                       + [f"{v:.6f}" for v in l["p_calc"]] + [f"{v:.6f}" for v in l["p_sim"]]
                       + [f"{l['erro_pos_mm']:.3e}", f"{l['erro_ori_graus']:.3e}"])

    # ---- tabela markdown ----
    tab = ["| Configuração | q (graus) | Ponta calculada (m) | Erro posição (mm) | Erro orientação (°) |",
           "|---|---|---|---|---|"]
    for l in linhas:
        qs = ", ".join(f"{v:.1f}" for v in l["q_graus"])
        p = ", ".join(f"{v:.4f}" for v in l["p_calc"])
        tab.append(f"| {l['nome']} | {qs} | ({p}) | {l['erro_pos_mm']:.2e} | {l['erro_ori_graus']:.2e} |")
    max_pos = max(l["erro_pos_mm"] for l in linhas)
    max_ori = max(l["erro_ori_graus"] for l in linhas)
    tab.append("")
    tab.append(f"Erro máximo: posição {max_pos:.2e} mm, orientação {max_ori:.2e}°. "
               f"Critério: < {LIMITE_POS_MM} mm e < {LIMITE_ORI_GRAUS}°.")
    (FIGURAS / "parte_a_tabela.md").write_text("\n".join(tab) + "\n", encoding="utf-8")

    # ---- terminal ----
    print(f"{'configuração':22s} {'erro pos (mm)':>14s} {'erro ori (°)':>13s}")
    for l in linhas:
        print(f"{l['nome']:22s} {l['erro_pos_mm']:14.2e} {l['erro_ori_graus']:13.2e}")
    aprovado = max_pos < LIMITE_POS_MM and max_ori < LIMITE_ORI_GRAUS
    print(f"\nErro máximo: posição {max_pos:.2e} mm, orientação {max_ori:.2e} graus "
          f"-> {'APROVADO' if aprovado else 'REPROVADO'} (critério < 1 mm e < 0,5°)")

    # ---- gráfico dos erros ----
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    nomes = [l["nome"] for l in linhas]
    piso = 1e-16  # para mostrar erro zero em escala log
    fig, ax = plt.subplots(1, 2, figsize=(12, 5.5), sharey=True)
    ax[0].barh(nomes, [max(l["erro_pos_mm"], piso) for l in linhas], color="#2b5797")
    ax[0].axvline(LIMITE_POS_MM, color="r", ls="--", label="critério: 1 mm")
    ax[0].set_xscale("log"); ax[0].set_xlabel("erro de posição (mm)"); ax[0].legend()
    ax[1].barh(nomes, [max(l["erro_ori_graus"], piso) for l in linhas], color="#2e7d32")
    ax[1].axvline(LIMITE_ORI_GRAUS, color="r", ls="--", label="critério: 0,5°")
    ax[1].set_xscale("log"); ax[1].set_xlabel("erro de orientação (graus)"); ax[1].legend()
    ax[0].invert_yaxis()
    fig.suptitle("Parte A: fkine (produto de exponenciais) × pose da ponta no MuJoCo")
    fig.tight_layout()
    fig.savefig(FIGURAS / "parte_a_erros.png", dpi=150)
    plt.close(fig)

    # ---- imagens do simulador com os eixos calculados ----
    try:
        from simulacao.render import camera_livre, renderizar
        escolhidas = ["home", "J1 base máx", "J6 punho 3 máx", "aleatória 2"]
        configs = dict(configuracoes_de_teste())
        fig, axs = plt.subplots(2, 2, figsize=(12, 9))
        for a, nome in zip(axs.ravel(), escolhidas):
            q = configs[nome]
            pose_ponta_simulador(modelo, dados, q)  # posiciona o robô
            img = renderizar(modelo, dados, camera_livre(), poses_extras=[fkine(q)])
            a.imshow(img); a.set_axis_off()
            a.set_title(f"{nome}: q = ({', '.join(f'{v:.0f}' for v in np.degrees(q))})°", fontsize=10)
        fig.suptitle("Eixos da pose calculada pela fkine (x vermelho, y verde, z azul) sobre o robô do MuJoCo")
        fig.tight_layout()
        fig.savefig(FIGURAS / "parte_a_configuracoes.png", dpi=120)
        plt.close(fig)
    except Exception as erro:  # sem placa de vídeo/OpenGL: a tabela continua valendo
        print(f"(imagens não geradas: {erro})")

    print(f"\nArquivos salvos em {FIGURAS}")


if __name__ == "__main__":
    main()
