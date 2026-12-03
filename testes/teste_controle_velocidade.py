"""
Etapa 4: teste da infraestrutura de controle de velocidade.

1. Robô parado (comando zero) por 3 s: a compensação de gravidade segura o braço?
2. Degrau de velocidade nas juntas: o motor em modo velocidade segue o comando?
3. Laço resolved-rate completo numa reta curta, com a figura de três painéis.

Saídas: figuras/etapa4_motores.png, figuras/etapa4_demo_tres_paineis.png,
        figuras/etapa4_demo.csv
Rodar (da pasta do projeto):  python testes/teste_controle_velocidade.py
"""

import sys
from pathlib import Path

import mujoco
import numpy as np

RAIZ = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(RAIZ))

from cenarios.controle_velocidade import Config, Simulacao, q_inicial_para, reta, salvar_csv  # noqa: E402
from cenarios.graficos import figura_tres_paineis  # noqa: E402
from cinematica.z1_parametros import HOME  # noqa: E402
from simulacao.carregar import carregar_modelo_velocidade, indices_juntas  # noqa: E402

FIGURAS = RAIZ / "figuras"
PARA_BAIXO = np.array([[0, 0, 1], [0, 1, 0], [-1, 0, 0]], float)  # eixo x da ferramenta = -z


def main():
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    FIGURAS.mkdir(exist_ok=True)
    m, d = carregar_modelo_velocidade()
    qadr = indices_juntas(m)
    dof = [m.joint(f"joint{i}").dofadr[0] for i in range(1, 7)]
    dt = m.opt.timestep

    # 1. parado
    d.qpos[qadr] = HOME
    mujoco.mj_forward(m, d)
    for _ in range(int(3 / dt)):
        d.ctrl[:] = 0.0
        mujoco.mj_step(m, d)
    deriva = np.degrees(np.abs(d.qpos[qadr] - HOME)).max()
    print(f"1. Parado por 3 s com comando zero: maior deriva = {deriva:.2e} graus")

    # 2. degrau de velocidade
    d.qpos[qadr] = np.radians([0, 90, -90, 0, 0, 0])
    d.qvel[:] = 0.0
    mujoco.mj_forward(m, d)
    from cenarios.controle_velocidade import ACEL_MAX
    comando = np.array([1.0, 0.5, -0.5, 1.0, 1.0, 1.0])  # rad/s
    t, cmd, med = [], [], []
    c = np.zeros(6)
    for k in range(int(1.0 / dt)):
        alvo = comando if 0.1 <= k * dt < 0.8 else np.zeros(6)
        c = np.clip(alvo, c - ACEL_MAX * dt, c + ACEL_MAX * dt)  # rampa de aceleração
        d.ctrl[:] = c
        t.append(k * dt); cmd.append(c.copy()); med.append(d.qvel[dof].copy())
        mujoco.mj_step(m, d)
    cmd, med = np.array(cmd), np.array(med)
    regime = (np.array(t) > 0.5) & (np.array(t) < 0.8)
    razao = med[regime].mean(axis=0) / comando
    print("2. Degrau de velocidade (com rampa de 15 rad/s²): medido/comandado em regime = "
          + ", ".join(f"J{i + 1} {r:.3f}" for i, r in enumerate(razao)))

    fig, ax = plt.subplots(figsize=(10, 4))
    for i in range(6):
        ax.plot(t, cmd[:, i], "--", color=f"C{i}", lw=1.4)
        ax.plot(t, med[:, i], color=f"C{i}", lw=1, label=f"J{i + 1}")
    ax.set_xlabel("tempo (s)"); ax.set_ylabel("velocidade da junta (rad/s)")
    ax.set_title("Motores em modo velocidade: comando com rampa de aceleração (tracejado) × medido (contínuo)")
    ax.legend(ncol=6, fontsize=8); ax.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(FIGURAS / "etapa4_motores.png", dpi=130)
    plt.close(fig)

    # 3. laço resolved-rate numa reta de 20 cm sobre a bancada, ferramenta para baixo
    duracao, traj = reta([0.30, 0.10, 0.22], [0.30, -0.10, 0.22], PARA_BAIXO, v_max=0.08, a_max=0.2)
    q0 = q_inicial_para(traj, HOME)
    sim = Simulacao(q0, Config(metodo="dls", K=10.0))
    dados = sim.rodar(traj, duracao + 0.5)
    salvar_csv(dados, FIGURAS / "etapa4_demo.csv")
    figura_tres_paineis(dados, "Etapa 4 (teste): reta de 20 cm, ferramenta para baixo, motores em modo velocidade",
                        FIGURAS / "etapa4_demo_tres_paineis.png")
    print(f"3. Reta de 20 cm: erro máximo {1000 * dados['e_pos'].max():.2f} mm, "
          f"erro de orientação máximo {np.degrees(dados['e_ori'].max()):.3f}°, "
          f"|v| máxima medida {np.linalg.norm(dados['v'], axis=1).max():.3f} m/s (desejada 0,08), "
          f"maior torque {np.abs(dados['torque']).max():.1f} N·m")
    print(f"\nArquivos salvos em {FIGURAS}")


if __name__ == "__main__":
    main()
