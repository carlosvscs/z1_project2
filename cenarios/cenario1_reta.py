"""
Cenário 1: movimento cartesiano a velocidade controlada.

A ponta leva o "tubo" em LINHA RETA de cima do tubo-alvo (estante) até cima da vaga da
centrífuga, com perfil de velocidade TRAPEZOIDAL (até 10 cm/s, aceleração de 25 cm/s²) e a
ferramenta sempre apontando para baixo (o tubo fica na vertical). É o movimento linear
(MoveL) que no Projeto 1 era feito no espaço das juntas (lá a ponta fazia uma curva).

Também roda uma variante com o ponto final mais alto (a pose do Projeto 1, 27 cm), em que o
punho 1 entra na margem de 2° do limite real de 80°: mostra o tratamento de limite.

Saídas em figuras/: cenario1_tres_paineis.png, cenario1.csv,
                    cenario1_limite_tres_paineis.png, cenario1_limite.csv, cenario1_resumo.md
Rodar (da pasta do projeto):  python cenarios/cenario1_reta.py
"""

import sys
from pathlib import Path

import numpy as np

RAIZ = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(RAIZ))

from cenarios.controle_velocidade import Config, Simulacao, q_inicial_para, reta, salvar_csv  # noqa: E402
from cenarios.graficos import figura_tres_paineis  # noqa: E402

FIGURAS = RAIZ / "figuras"
PARA_BAIXO = np.array([[0, 0, 1], [0, 1, 0], [-1, 0, 0]], float)  # eixo x da ferramenta = -z
ACIMA_DO_TUBO = [0.278, 0.25, 0.20]        # 8,6 cm acima da tampa amarela
ACIMA_DA_VAGA = [0.225, -0.28, 0.24]       # 5,5 cm acima da vaga amarela do rotor
ACIMA_DA_VAGA_ALTO = [0.225, -0.28, 0.27]  # a altura usada no Projeto 1
V_MAX, A_MAX = 0.10, 0.25                  # m/s e m/s²
Q_CHUTE = np.radians([42, 116, -89, 63, 0, 0])


def rodar(p_fim):
    duracao, traj = reta(ACIMA_DO_TUBO, p_fim, PARA_BAIXO, V_MAX, A_MAX)
    q0 = q_inicial_para(traj, Q_CHUTE)
    dados = Simulacao(q0, Config(metodo="dls")).rodar(traj, duracao + 0.6)
    return duracao, dados


def resumo(nome, duracao, d):
    v = np.linalg.norm(d["v"], axis=1)
    vd = np.linalg.norm(d["v_d"], axis=1)
    constante = vd > 0.999 * V_MAX
    return (f"| {nome} | {duracao:.2f} s | {1000 * d['e_pos'].max():.2f} mm | "
            f"{1000 * d['e_pos'][constante].mean():.2f} mm | {1000 * np.abs(v - vd)[constante].max():.2f} mm/s | "
            f"{np.degrees(d['e_ori'].max()):.3f}° | {d['sigma_min'].min():.3f} | "
            f"{np.degrees(np.abs(d['qd']).max()):.0f}°/s | {np.abs(d['torque']).max():.1f} N·m | "
            f"{'sim (' + str(int(d['juntas_paradas'].max())) + ' junta)' if d['juntas_paradas'].max() else 'não'} |")


def main():
    FIGURAS.mkdir(exist_ok=True)
    duracao, d = rodar(ACIMA_DA_VAGA)
    salvar_csv(d, FIGURAS / "cenario1.csv")
    figura_tres_paineis(d, "Cenário 1: reta da estante até a centrífuga, 10 cm/s, perfil trapezoidal, "
                           "ferramenta para baixo", FIGURAS / "cenario1_tres_paineis.png")

    duracao_alto, d_alto = rodar(ACIMA_DA_VAGA_ALTO)
    salvar_csv(d_alto, FIGURAS / "cenario1_limite.csv")
    figura_tres_paineis(d_alto, "Cenário 1, variante: ponto final a 27 cm, o punho 1 entra na margem do limite real de 80°",
                        FIGURAS / "cenario1_limite_tres_paineis.png")

    # q4 que a pose final alta exigiria, com os limites do MODELO (mais folgados que os reais)
    from cinematica.ik import ikine_uma
    T_fim = np.eye(4)
    T_fim[:3, :3], T_fim[:3, 3] = PARA_BAIXO, ACIMA_DA_VAGA_ALTO
    q4_necessario = np.degrees(ikine_uma(T_fim, d_alto["q"][-1]).q[3])
    linhas = ["# Cenário 1: reta a velocidade controlada", "",
              f"Reta de {np.linalg.norm(np.subtract(ACIMA_DA_VAGA, ACIMA_DO_TUBO)):.3f} m, "
              f"v_max = {V_MAX} m/s, a_max = {A_MAX} m/s², ferramenta para baixo, DLS com λ adaptativo, K = 10 s⁻¹.", "",
              "| Execução | Duração | Erro máx. | Erro médio (v constante) | Erro de velocidade (v constante) | "
              "Erro de orientação máx. | σ_min mínimo | max q̇ | max torque | Limite de posição atuou? |",
              "|---|---|---|---|---|---|---|---|---|---|",
              resumo("ponto final a 24 cm", duracao, d),
              resumo("variante: ponto final a 27 cm", duracao_alto, d_alto), "",
              f"Na variante, a pose final exige o punho 1 em {q4_necessario:.1f}°: dentro do limite real de 80° "
              "(o modelo deixaria ir até 87°), mas dentro da margem de segurança de 2°. O controlador zerou a "
              "velocidade dessa junta ao entrar na margem e a ponta parou "
              f"{1000 * d_alto['e_pos'][-1]:.1f} mm antes do fim da reta. Por isso o cenário principal termina "
              "3 cm mais baixo."]
    (FIGURAS / "cenario1_resumo.md").write_text("\n".join(linhas) + "\n", encoding="utf-8")
    print("\n".join(linhas))


if __name__ == "__main__":
    main()
