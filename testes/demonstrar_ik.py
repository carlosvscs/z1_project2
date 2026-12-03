"""
Parte B: múltiplas soluções no simulador e tratamento de falhas.

1. Múltiplas soluções: uma mesma pose da ferramenta, todas as soluções encontradas dentro
   dos limites, cada uma renderizada no MuJoCo (com checagem de colisão) e qual delas o
   código escolhe a partir de home.
2. Quantas soluções existiriam SEM os limites das juntas (para comparar).
3. Casos de falha: posição fora do alcance, orientação impossível pelos limites e pose
   gerada com uma junta fora do limite. O código precisa avisar, não devolver lixo.

Saídas: figuras/parte_b_solucoes.png e figuras/parte_b_casos.md
Rodar (da pasta do projeto):  python testes/demonstrar_ik.py      (cerca de 1 minuto)
"""

import sys
from pathlib import Path

import numpy as np

RAIZ = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(RAIZ))

from cinematica.fk import fkine  # noqa: E402
from cinematica.ik import (IKInalcancavel, IKNaoConvergiu, escolher_solucao,  # noqa: E402
                           ikine, ikine_todas, ikine_uma)
from cinematica.z1_parametros import HOME, LIMITES_MODELO  # noqa: E402
from simulacao.carregar import carregar_modelo, contatos, pose_ponta_simulador  # noqa: E402

FIGURAS = RAIZ / "figuras"
# Pose de exemplo: ponta perto da base, do lado da centrífuga, inclinada.
# Tem 2 soluções dentro dos limites; uma delas bate na centrífuga.
Q_EXEMPLO = np.radians([-43.4, 88.2, -38.7, 71.2, -53.7, 138.7])
# Ferramenta apontando para baixo (eixo x da ferramenta = -z do mundo)
PARA_BAIXO = np.array([[0, 0, 1], [0, 1, 0], [-1, 0, 0]], float)


def fmt(q):
    return "(" + ", ".join(f"{v:.1f}" for v in np.degrees(q)) + ")°"


def solucoes_sem_limites(T_d, n=300):
    sem = np.array([[-np.pi, np.pi]] * 6)
    rng = np.random.default_rng(0)
    achadas = []
    for _ in range(n):
        r = ikine_uma(T_d, rng.uniform(-np.pi, np.pi, 6), sem)
        if r.sucesso:
            q = (r.q + np.pi) % (2 * np.pi) - np.pi
            if not any(np.max(np.abs(np.cos(q) - np.cos(a)) + np.abs(np.sin(q) - np.sin(a))) < 1e-3
                       for a in achadas):
                achadas.append(q)
    return achadas


def main():
    FIGURAS.mkdir(exist_ok=True)
    modelo, dados = carregar_modelo()
    linhas_md = ["# Parte B: múltiplas soluções e casos de falha", ""]

    # ---------- 1. múltiplas soluções ----------
    T_d = fkine(Q_EXEMPLO)
    sols = ikine_todas(T_d)
    colide = lambda q: bool(contatos(modelo, dados, q))  # noqa: E731
    escolhida = escolher_solucao(sols, HOME, colide)
    linhas_md += [f"## Pose de exemplo: ponta em {np.round(T_d[:3, 3], 3)} m", "",
                  f"Soluções dentro dos limites: **{len(sols)}**", ""]
    nomes = []
    for k, s in enumerate(sols):
        base_de_frente = np.cos(s.q[0] - np.arctan2(T_d[1, 3], T_d[0, 3])) > 0
        nome = "base de frente para o alvo" if base_de_frente else "base de costas, braço inclinado para trás"
        nomes.append(nome)
        cont = contatos(modelo, dados, s.q)
        linhas_md.append(f"- Solução {k + 1} ({nome}): q = {fmt(s.q)}; "
                         f"colisão: {', '.join(cont) if cont else 'nenhuma'}; "
                         f"distância até home: {np.linalg.norm(s.q - HOME):.2f} rad"
                         + (" ← **escolhida**" if s is escolhida else ""))
    linhas_md += ["", "Critério de escolha: entre as soluções sem colisão, a mais próxima da "
                      "configuração atual do robô (menor movimento das juntas).", ""]

    sem = solucoes_sem_limites(T_d)
    linhas_md += [f"Sem os limites das juntas, a mesma pose tem **{len(sem)}** soluções distintas "
                  "(arranjos de base, cotovelo e punho). Os limites do Z1 (J2 de 0 a 170°, J3 só "
                  "negativo, J4 ±87°, J5 ±77°) eliminam as outras.", ""]

    # figura
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from simulacao.render import camera_livre, renderizar

    fig, axs = plt.subplots(1, len(sols), figsize=(6.2 * len(sols), 5.4))
    axs = np.atleast_1d(axs)
    for a, s, nome in zip(axs, sols, nomes):
        pose_ponta_simulador(modelo, dados, s.q)
        img = renderizar(modelo, dados, camera_livre(lookat=(0.05, -0.1, 0.2), distancia=1.1, azimute=200, elevacao=-22),
                         poses_extras=[T_d])
        a.imshow(img); a.set_axis_off()
        cont = contatos(modelo, dados, s.q)
        marca = "  ✔ escolhida" if s is escolhida else ("  ✘ descartada: colide" if cont else "")
        a.set_title(f"{nome}{marca}\nq = {fmt(s.q)}", fontsize=10)
    fig.suptitle("Parte B: a mesma pose da ferramenta (eixos coloridos) com duas configurações do robô")
    fig.tight_layout(rect=(0, 0, 1, 0.92))
    fig.savefig(FIGURAS / "parte_b_solucoes.png", dpi=120)
    plt.close(fig)

    # ---------- 2. casos de falha ----------
    linhas_md += ["## Casos de falha", ""]
    casos = []
    T = np.eye(4); T[:3, 3] = (0.9, 0.0, 0.2)
    casos.append(("Posição fora do alcance: ponta a 0,9 m na frente", T))
    T = np.eye(4); T[:3, :3] = PARA_BAIXO; T[:3, 3] = (0.2, -0.25, 0.35)
    casos.append(("Dentro do alcance, mas orientação impossível: ferramenta para baixo a 35 cm "
                  "de altura sobre a centrífuga", T))
    casos.append(("Pose gerada com o punho 2 (J5) em 100°, fora do limite de ±77°",
                  fkine(np.radians([0, 90, -90, 0, 100, 0]))))
    for descricao, T in casos:
        try:
            r = ikine(T, q_atual=HOME)
            resultado = f"solução válida encontrada: q = {fmt(r.q)}"
        except IKInalcancavel as erro:
            resultado = f"**IKInalcancavel**: {erro}"
        except IKNaoConvergiu as erro:
            resultado = f"**IKNaoConvergiu**: {erro}"
        linhas_md.append(f"- {descricao} → {resultado}")
        print(f"- {descricao}\n    -> {resultado}")
    # explicação do segundo caso: existe solução sem limites?
    T = casos[1][1]
    sem = solucoes_sem_limites(T, n=150)
    if sem:
        q = sem[0]
        fora = [f"J{i + 1} = {np.degrees(q[i]):.0f}°" for i in range(6)
                if not LIMITES_MODELO[i, 0] - 1e-9 <= q[i] <= LIMITES_MODELO[i, 1] + 1e-9]
        linhas_md += ["", f"No segundo caso a pose existe matematicamente (sem limites há solução, por "
                          f"exemplo q = {fmt(q)}), mas ela exige {', '.join(fora)}: fora dos limites."]

    (FIGURAS / "parte_b_casos.md").write_text("\n".join(linhas_md) + "\n", encoding="utf-8")
    print("\n" + "\n".join(linhas_md[:12]))
    print(f"\nArquivos salvos em {FIGURAS}")


if __name__ == "__main__":
    main()
