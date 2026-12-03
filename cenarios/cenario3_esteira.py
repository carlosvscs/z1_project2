"""
Cenário 3: seguir um tubo de amostra numa esteira (alvo móvel).

Ligação com o Projeto 1: em laboratórios automatizados os tubos chegam por esteiras. Para
pegar um tubo sem parar a esteira, a garra precisa acompanhá-lo por cima, na mesma velocidade.

Montagem:
  - uma esteira paralela ao eixo y, 46 cm à frente da base; o tubo anda a 6 cm/s no sentido -y;
  - a ponta acompanha um ponto 3 cm acima da tampa do tubo, com a ferramenta para baixo;
  - antes, o código calcula a JANELA ALCANÇÁVEL: o trecho da esteira em que existe solução de
    cinemática inversa dentro dos limites reais (com folga de 2,5° para a margem do
    controlador). O robô espera o tubo na entrada da janela, acompanha até a saída e para.

Por que exige controle de velocidade: o alvo não para. Com o termo de alimentação direta
(x_ponto_d = velocidade do tubo) a ponta anda junto com o tubo; só com a correção de posição
(K·e) ela fica sempre atrasada de v/K. As duas execuções são comparadas.

Saídas em figuras/: cenario3_cena.png, cenario3_tres_paineis.png, cenario3_sem_ff_tres_paineis.png,
                    cenario3_comparacao.png, cenario3*.csv, cenario3_resumo.md
Rodar (da pasta do projeto):  python cenarios/cenario3_esteira.py      (cerca de 1 minuto)
"""

import sys
from pathlib import Path

import numpy as np

RAIZ = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(RAIZ))

from cenarios.controle_velocidade import Config, Simulacao, salvar_csv  # noqa: E402
from cenarios.graficos import figura_comparacao, figura_tres_paineis  # noqa: E402
from cinematica.ik import ikine, ikine_todas, ikine_uma  # noqa: E402
from cinematica.z1_parametros import LIMITES_MODELO, LIMITES_USADOS  # noqa: E402
from simulacao.carregar import ESTEIRA_TOPO, ESTEIRA_X, TUBO_ALTURA  # noqa: E402

FIGURAS = RAIZ / "figuras"
PARA_BAIXO = np.array([[0, 0, 1], [0, 1, 0], [-1, 0, 0]], float)
V_ESTEIRA = 0.06                                  # m/s, no sentido -y
Y_TUBO_INICIAL = 0.40                             # m
ALTURA_ALVO = ESTEIRA_TOPO + TUBO_ALTURA + 0.03   # 3 cm acima da tampa
FOLGA = np.radians(2.5)
DURACAO = 13.0


def janela_alcancavel(limites, passo=0.01):
    """Maior trecho contínuo |y| <= y_max da esteira com IK dentro dos limites (com folga)."""
    lim = limites.copy()
    lim[:, 0] += FOLGA
    lim[:, 1] -= FOLGA
    T = np.eye(4)
    T[:3, :3], T[:3, 3] = PARA_BAIXO, (ESTEIRA_X, 0.0, ALTURA_ALVO)
    sols = ikine_todas(T, lim)
    if not sols:
        return 0.0, 0.0
    extremos = []
    for sinal in (1, -1):
        q, ultimo = sols[0].q.copy(), 0.0
        for y in np.arange(passo, 0.8, passo) * sinal:
            T[:3, 3] = (ESTEIRA_X, y, ALTURA_ALVO)
            r = ikine_uma(T, q, lim)
            if not r.sucesso:
                break
            q, ultimo = r.q, y
        extremos.append(ultimo)
    return extremos[1], extremos[0]   # (y_min, y_max)


def main():
    FIGURAS.mkdir(exist_ok=True)
    y_min, y_max = janela_alcancavel(LIMITES_USADOS)
    y_min_mod, y_max_mod = janela_alcancavel(LIMITES_MODELO)
    print(f"Janela alcançável com os limites reais:  y de {y_min:+.2f} a {y_max:+.2f} m")
    print(f"Janela com os limites do modelo (87°...): y de {y_min_mod:+.2f} a {y_max_mod:+.2f} m")

    def y_tubo(t):
        return Y_TUBO_INICIAL - V_ESTEIRA * t

    t_entrada = (Y_TUBO_INICIAL - y_max) / V_ESTEIRA
    t_saida = (Y_TUBO_INICIAL - y_min) / V_ESTEIRA

    def traj(t):
        y = y_tubo(t)
        dentro = y_min <= y <= y_max
        p = np.array([ESTEIRA_X, np.clip(y, y_min, y_max), ALTURA_ALVO])
        v = np.array([0.0, -V_ESTEIRA, 0.0]) if dentro else np.zeros(3)
        return p, PARA_BAIXO, v, np.zeros(3)

    def mover_tubo(t, m, d):
        d.mocap_pos[0] = (ESTEIRA_X, y_tubo(t), ESTEIRA_TOPO)

    T0 = np.eye(4)
    T0[:3, :3], T0[:3, 3] = PARA_BAIXO, (ESTEIRA_X, y_max, ALTURA_ALVO)
    q0 = ikine(T0, q_atual=np.radians([20, 130, -110, 70, 0, 20])).q

    execucoes = []
    for rotulo, arq, ff in [("com alimentação direta (x_ponto_d)", "cenario3", True),
                            ("sem alimentação direta (só K·e)", "cenario3_sem_ff", False)]:
        d = Simulacao(q0, Config(metodo="dls", feedforward=ff), esteira=True,
                      ao_passo=mover_tubo).rodar(traj, DURACAO)
        salvar_csv(d, FIGURAS / f"{arq}.csv")
        marcas = [(t_entrada, "tubo entra na janela"), (t_saida, "tubo sai da janela")]
        figura_tres_paineis(d, f"Cenário 3 ({rotulo}): seguir o tubo na esteira a {100 * V_ESTEIRA:.0f} cm/s",
                            FIGURAS / f"{arq}_tres_paineis.png", marcas_extras=marcas)
        execucoes.append((rotulo, d))

    figura_comparacao(execucoes, "Cenário 3: acompanhar o tubo com e sem a velocidade do alvo na lei de controle",
                      FIGURAS / "cenario3_comparacao.png")

    def stats(d):
        t = d["t"]
        regime = (t > t_entrada + 1.0) & (t < t_saida - 0.2)
        return (1000 * d["e_pos"][regime].mean(), 1000 * d["e_pos"][(t > t_entrada) & (t < t_saida)].max(),
                d["sigma_min"][(t > t_entrada) & (t < t_saida)].min(), np.degrees(np.abs(d["qd"]).max()))

    linhas = ["# Cenário 3: seguir o tubo na esteira", "",
              f"Esteira em x = {ESTEIRA_X} m, tubo a {100 * V_ESTEIRA:.0f} cm/s no sentido −y, ponta 3 cm acima da tampa "
              f"(z = {ALTURA_ALVO:.3f} m), ferramenta para baixo, DLS adaptativo, K = 10 s⁻¹.", "",
              "**Janela alcançável** (IK dentro dos limites, com 2,5° de folga):", "",
              f"- com os limites reais da folha de dados: y de {y_min:+.2f} a {y_max:+.2f} m "
              f"(**{100 * (y_max - y_min):.0f} cm**, {(y_max - y_min) / V_ESTEIRA:.1f} s de acompanhamento);",
              f"- com os limites do modelo do Menagerie: y de {y_min_mod:+.2f} a {y_max_mod:+.2f} m "
              f"({100 * (y_max_mod - y_min_mod):.0f} cm).", "",
              "O que limita é o punho 1: com a ferramenta para baixo e longe da base, J4 precisa passar de 77,5° "
              "(80° do limite real menos a folga). O limite real tira "
              f"{100 * ((y_max_mod - y_min_mod) - (y_max - y_min)):.0f} cm da janela em relação ao modelo.", "",
              "| Execução | erro médio acompanhando | erro máximo acompanhando | σ_min mínimo | max q̇ |",
              "|---|---|---|---|---|"]
    for rotulo, d in execucoes:
        em, ex, smin, qd = stats(d)
        linhas.append(f"| {rotulo} | {em:.2f} mm | {ex:.2f} mm | {smin:.3f} | {qd:.0f}°/s |")
    linhas += ["", f"Sem a alimentação direta, o erro em regime é cerca de v/K = {V_ESTEIRA}/10 = "
                   f"{1000 * V_ESTEIRA / 10:.0f} mm: a ponta só anda quando já está atrasada. Com x_ponto_d na lei de "
                   "controle, ela anda junto com o tubo e o erro cai para a fração de milímetro que sobra do atrito "
                   "das juntas. É isso que torna o controle de velocidade necessário aqui: o alvo não para."]
    (FIGURAS / "cenario3_resumo.md").write_text("\n".join(linhas) + "\n", encoding="utf-8")
    print("\n".join(linhas))
    quadros_da_cena(execucoes[0][1], y_tubo)


def quadros_da_cena(d, y_tubo, instantes=(2.0, 6.5, 11.0)):
    """Três quadros do simulador, reproduzindo os ângulos medidos (figuras/cenario3_cena.png)."""
    try:
        import matplotlib.pyplot as plt
        import mujoco
        from simulacao.carregar import carregar_modelo_velocidade, indices_juntas
        from simulacao.render import camera_livre
        m, dd = carregar_modelo_velocidade(esteira=True)
        qa = indices_juntas(m)
        fig, axs = plt.subplots(1, len(instantes), figsize=(16, 4.6))
        for ax, t in zip(axs, instantes):
            k = int(np.searchsorted(d["t"], t))
            dd.qpos[qa] = d["q"][k]
            dd.mocap_pos[0] = (ESTEIRA_X, y_tubo(t), ESTEIRA_TOPO)
            mujoco.mj_forward(m, dd)
            r = mujoco.Renderer(m, 480, 640)
            r.update_scene(dd, camera=camera_livre(lookat=(0.3, 0.0, 0.15), distancia=1.3, azimute=200, elevacao=-25))
            ax.imshow(r.render())
            r.close()
            ax.set_axis_off()
            ax.set_title(f"t = {t} s")
        fig.suptitle("Cenário 3: o robô espera o tubo, acompanha dentro da janela e para na saída")
        fig.tight_layout()
        fig.savefig(FIGURAS / "cenario3_cena.png", dpi=110)
        plt.close(fig)
    except Exception as erro:
        print(f"(quadros não gerados: {erro})")


if __name__ == "__main__":
    main()
