"""
Cenário 2: passagem perto de uma singularidade (a de ombro, a única alcançável pelo Z1).

Construção da trajetória:
  1. pega uma configuração exatamente singular (centro do punho sobre o eixo da base),
     a mesma família mostrada na Parte C: q = (0, 40, q3*, 40, 0, 0)°;
  2. a ponta anda em linha reta na DIREÇÃO PERDIDA (lateral, eixo y), passando 12 mm à
     frente do ponto singular, com a orientação da ferramenta fixa;
  3. para acompanhar, a base precisa girar quase 180° num intervalo curto: quanto mais
     perto do eixo, mais rápido.

Três execuções, mesmos limites reais (velocidade, posição e aceleração):
  - pseudoinversa pura;
  - DLS com λ adaptativo: λ = λ_max·sqrt(1 − (σ_min/σ_alerta)²) abaixo de σ_alerta = 0,03,
    com λ_max = 0,01 (justificativa no resumo);
  - DLS com λ_max = 0,03, para mostrar o que acontece quando o amortecimento é exagerado.

Saídas em figuras/: cenario2_pinv_tres_paineis.png, cenario2_dls_tres_paineis.png,
                    cenario2_comparacao.png, cenario2_*.csv, cenario2_resumo.md
Rodar (da pasta do projeto):  python cenarios/cenario2_singularidade.py
"""

import sys
from pathlib import Path

import numpy as np

RAIZ = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(RAIZ))

from cenarios.controle_velocidade import Config, Simulacao, q_inicial_para, reta, salvar_csv  # noqa: E402
from cenarios.graficos import figura_comparacao, figura_tres_paineis  # noqa: E402
from cinematica.diferencial import fator_ombro  # noqa: E402
from cinematica.fk import fkine  # noqa: E402

FIGURAS = RAIZ / "figuras"
AFASTAMENTO = 0.012       # m: a reta passa 12 mm à frente do ponto singular
MEIO_CURSO = 0.15         # m para cada lado
V_MAX, A_MAX = 0.04, 0.2  # m/s e m/s²
SIGMA_ALERTA = 0.03
LAMBDA_BOM = 0.01
LAMBDA_EXAGERADO = 0.03


def configuracao_singular():
    from scipy.optimize import brentq
    q = np.radians([0.0, 40.0, -47.0, 40.0, 0.0, 0.0])
    f = lambda q3: fator_ombro([q[0], q[1], q3, q[3], q[4], q[5]])  # noqa: E731
    q[2] = brentq(f, np.radians(-60), np.radians(-35))
    return q


def main():
    FIGURAS.mkdir(exist_ok=True)
    q_s = configuracao_singular()
    T_s = fkine(q_s)
    p_s, R_s = T_s[:3, 3], T_s[:3, :3]
    inicio = p_s + [AFASTAMENTO, MEIO_CURSO, 0.0]
    fim = p_s + [AFASTAMENTO, -MEIO_CURSO, 0.0]
    duracao, traj = reta(inicio, fim, R_s, V_MAX, A_MAX)
    q0 = q_inicial_para(traj, np.radians([60, 40, -47, 40, 0, 0]))

    execucoes = [
        ("pseudoinversa", "pinv", Config(metodo="pinv")),
        (f"DLS λ_max = {LAMBDA_BOM}", "dls", Config(metodo="dls", lam_max=LAMBDA_BOM, sigma_alerta=SIGMA_ALERTA)),
        (f"DLS λ_max = {LAMBDA_EXAGERADO}", "dls_exagerado",
         Config(metodo="dls", lam_max=LAMBDA_EXAGERADO, sigma_alerta=SIGMA_ALERTA)),
    ]
    resultados = []
    for rotulo, arq, cfg in execucoes:
        d = Simulacao(q0, cfg).rodar(traj, duracao + 1.0)
        salvar_csv(d, FIGURAS / f"cenario2_{arq}.csv")
        resultados.append((rotulo, arq, d))
        print(f"{rotulo}: erro máx {1000 * d['e_pos'].max():.1f} mm")

    for rotulo, arq, d in resultados[:2]:
        figura_tres_paineis(d, f"Cenário 2 ({rotulo}): reta lateral passando {1000 * AFASTAMENTO:.0f} mm "
                               "da singularidade de ombro, 4 cm/s", FIGURAS / f"cenario2_{arq}_tres_paineis.png")
    figura_comparacao([(r, d) for r, _, d in resultados],
                      "Cenário 2: pseudoinversa × DLS na passagem perto da singularidade de ombro "
                      "(mesmas escalas, mesmos limites)", FIGURAS / "cenario2_comparacao.png")

    linhas = ["# Cenário 2: passagem perto da singularidade de ombro", "",
              f"Ponto singular: q = ({', '.join(f'{v:.1f}' for v in np.degrees(q_s))})°, ponta em "
              f"{np.round(p_s, 3)} m. A reta vai de {np.round(inicio, 3)} a {np.round(fim, 3)} m "
              f"(lateral, a direção perdida), {1000 * AFASTAMENTO:.0f} mm à frente do ponto singular, "
              f"a {V_MAX} m/s, com a orientação fixa.", "",
              "| Execução | max q̇ pedido por J# | max q̇ medido | escalonamento mínimo | erro máx. | "
              "erro de orientação máx. | erro final | σ_min mínimo | junta parada no limite? |",
              "|---|---|---|---|---|---|---|---|---|"]
    for rotulo, _, d in resultados:
        linhas.append(f"| {rotulo} | {np.degrees(np.abs(d['qd_bruto']).max()):.0f}°/s | "
                      f"{np.degrees(np.abs(d['qd']).max()):.0f}°/s | {d['escala'].min():.2f} | "
                      f"{1000 * d['e_pos'].max():.1f} mm | {np.degrees(d['e_ori'].max()):.1f}° | "
                      f"{1000 * d['e_pos'][-1]:.1f} mm | {d['sigma_min'].min():.4f} | "
                      f"{'sim' if d['juntas_paradas'].max() else 'não'} |")
    linhas += ["",
               "**Por que λ_max = 0,01.** No DLS, o ganho na direção quase singular é σ/(σ² + λ²), que nunca passa "
               "de 1/(2λ). Com a ponta a 4 cm/s, a velocidade de junta pedida nessa direção fica limitada a cerca "
               f"de 0,04/(2·{LAMBDA_BOM}) = 2 rad/s (115°/s), mais a correção K·e: abaixo dos 180°/s do motor. Foi o "
               "menor λ que manteve o pedido abaixo do limite nesta velocidade (testado: λ_max = 0,005 pediu 192°/s e "
               "0,007 pediu 183°/s). Longe da singularidade "
               f"(σ_min > {SIGMA_ALERTA}) λ = 0 e o DLS vira a pseudoinversa.", "",
               "**O que os números mostram.** A pseudoinversa pede mais que o motor aguenta perto da singularidade; "
               "quem a salva é o escalonamento de velocidade, que desacelera a ponta inteira. O DLS com λ bem "
               "escolhido pede menos (sem passar do limite) e paga com um erro um pouco maior durante a passagem. "
               "Com λ exagerado, o amortecimento é tão forte que a base não gira o suficiente: o robô entra na "
               "singularidade (σ_min chega a 0), onde o DLS tem ganho quase zero justamente na direção que precisava "
               "corrigir. O punho 1 vai parar na margem do limite de 80° e a ponta não consegue mais seguir a reta: "
               "o erro cresce até o fim."]
    (FIGURAS / "cenario2_resumo.md").write_text("\n".join(linhas) + "\n", encoding="utf-8")
    print("\n".join(linhas))


if __name__ == "__main__":
    main()
