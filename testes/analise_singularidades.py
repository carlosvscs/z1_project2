"""
Parte C.2: singularidades do Unitree Z1.

1. (opcional, --simbolico) recalcula det J com o sympy e mostra a fatoração.
2. Confere a fórmula fechada de det J (cinematica/diferencial.py) contra o determinante
   numérico da jacobiana em 500 configurações aleatórias.
3. Classifica as famílias de singularidade e diz se cada uma é alcançável com os limites.
4. Mostra no simulador uma singularidade de ombro alcançável e sem colisão, com a direção
   da ferramenta que "some" (u_min), e como sigma_min cai ao atravessá-la.

Saídas: figuras/parte_c_singularidades.md e figuras/parte_c_singularidade.png
Rodar (da pasta do projeto):  python testes/analise_singularidades.py [--simbolico]
"""

import sys
from pathlib import Path

import numpy as np

RAIZ = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(RAIZ))

from cinematica.diferencial import (Q3_COTOVELO_DOBRADO, Q3_COTOVELO_ESTICADO,  # noqa: E402
                                    det_jacobiana_formula, direcao_perdida, fator_ombro,
                                    medidas)
from cinematica.fk import fkine, fkine_cadeia  # noqa: E402
from cinematica.jacobiana import jacobiana  # noqa: E402
from cinematica.z1_parametros import EIXOS, LIMITES_MODELO  # noqa: E402
from simulacao.carregar import carregar_modelo, contatos, pose_ponta_simulador  # noqa: E402

FIGURAS = RAIZ / "figuras"
# Singularidade de ombro escolhida para mostrar (q3 resolvido para f_ombro = 0)
Q_OMBRO_BASE = np.radians([0.0, 40.0, -27.9, 40.0, 0.0, 0.0])


def det_simbolico():
    """Calcula e fatora det J com o sympy (leva cerca de 30 s)."""
    import sympy as sp
    q = sp.symbols("q1:7", real=True)

    def antissim(w):
        return sp.Matrix([[0, -w[2], w[1]], [w[2], 0, -w[0]], [-w[1], w[0], 0]])

    def exp_junta(w, p, th):
        W = antissim(w)
        R = sp.eye(3) + sp.sin(th) * W + (1 - sp.cos(th)) * W * W
        T = sp.eye(4)
        T[:3, :3] = R
        T[:3, 3] = (sp.eye(3) - R) * sp.Matrix(p)
        return T

    eixos = [(sp.Matrix(w), sp.Matrix([sp.nsimplify(c) for c in p])) for w, p in EIXOS]
    T = sp.eye(4)
    colunas = []
    for i, (w, p) in enumerate(eixos):
        z = T[:3, :3] * w
        o = T[:3, :3] * p + T[:3, 3]
        colunas.append(sp.Matrix.vstack(-z.cross(o), z))  # (v na origem; omega)
        T = T * exp_junta(w, p, q[i])
    J = sp.Matrix.hstack(*colunas).subs(q[0], 0)  # det não depende de q1
    d = sp.simplify(sp.expand_trig(J.det(method="berkowitz")))
    return sp.factor(sp.trigsimp(d))


def resolver_q3_ombro(q):
    """q3 em [-165°, 0] que zera f_ombro, mantendo as outras juntas de q."""
    from scipy.optimize import brentq
    f = lambda q3: fator_ombro([q[0], q[1], q3, q[3], q[4], q[5]])  # noqa: E731
    xs = np.radians(np.linspace(-165, 0, 331))
    for a, b in zip(xs[:-1], xs[1:]):
        if f(a) * f(b) < 0:
            return brentq(f, a, b)
    raise ValueError("sem raiz")


def main():
    FIGURAS.mkdir(exist_ok=True)
    md = ["# Parte C.2: singularidades do Unitree Z1", ""]

    if "--simbolico" in sys.argv:
        print("Calculando det J com o sympy...")
        expr = det_simbolico()
        print("det J =", expr)
        md += ["Fatoração obtida com o sympy:", "", f"    det J = {expr}", ""]

    # ---- conferência da fórmula ----
    rng = np.random.default_rng(5)
    difs = []
    for _ in range(500):
        q = rng.uniform(-np.pi, np.pi, 6)
        difs.append(abs(np.linalg.det(jacobiana(q)) - det_jacobiana_formula(q)))
    md += ["Fórmula fechada (q em rad, comprimentos do z1.xml em mm):", "",
           "    det J = 7/2e7 · (57 cos q3 − 218 sen q3) · (57 sen(q2+q3) − 350 cos q2 "
           "+ 218 cos(q2+q3) + 70 cos(q2+q3+q4)) · cos q5", "",
           f"Conferida contra o determinante numérico em 500 configurações aleatórias: "
           f"maior diferença {max(difs):.1e}.", ""]
    print(f"Fórmula de det J conferida em 500 configurações: maior diferença {max(difs):.1e}")

    # ---- classificação ----
    lim = np.degrees(LIMITES_MODELO)
    md += ["## Famílias de singularidade", "",
           "| Família | Condição | Tipo | Alcançável com os limites? | Direção que some |",
           "|---|---|---|---|---|",
           f"| Cotovelo esticado | q3 = {np.degrees(Q3_COTOVELO_ESTICADO):.2f}° | fronteira (borda externa) | "
           f"**não, por 0,35°**: o limite do cotovelo é {lim[2, 0]:.0f}° | afastar a ponta do ombro (radial) |",
           f"| Cotovelo dobrado | q3 = +{np.degrees(Q3_COTOVELO_DOBRADO):.2f}° | fronteira (borda interna) | "
           f"não: o limite é {lim[2, 1]:.0f}° (e o braço colide antes, em −1,4°) | aproximar a ponta do ombro |",
           "| Ombro | o centro do punho (cruzamento dos eixos de J5 e J6) fica sobre o eixo de J1 (f_ombro = 0) "
           "| interna | **sim** | mover a ponta para o lado, "
           "perpendicular ao plano do braço, sem girar a ferramenta |",
           f"| Punho | q5 = ±90° (eixo de J6 paralelo ao de J4) | interna | não: limite de ±{lim[4, 1]:.0f}° | "
           "uma rotação da ferramenta (J4 e J6 passam a fazer o mesmo giro) |", ""]

    # quão perto os limites deixam chegar
    perto = []
    q = np.radians([0, 90, -165, 0, 0, 0])
    s_cot = medidas(jacobiana(q))[3]
    q = np.radians([0, 90, -90, 0, 77, 0])
    s_pun = medidas(jacobiana(q))[3]
    q = np.radians([0, 90, -90, 0, 0, 0])
    s_L = medidas(jacobiana(q))[3]
    perto += [f"- Pose “L” (referência, longe de singularidades): σ_min = {s_L:.4f}",
              f"- Cotovelo no limite (q3 = −165°): σ_min = {s_cot:.4f}",
              f"- Punho 2 no limite (q5 = 77°): σ_min = {s_pun:.4f}"]
    md += ["Quão perto os limites deixam chegar (σ_min da jacobiana 6x6):", ""] + perto + [""]

    # ---- singularidade de ombro no simulador ----
    q_s = Q_OMBRO_BASE.copy()
    q_s[2] = resolver_q3_ombro(q_s)
    J = jacobiana(q_s)
    u, s_min = direcao_perdida(J)
    modelo, dados = carregar_modelo()
    cont = contatos(modelo, dados, q_s)
    md += ["## Singularidade de ombro mostrada no simulador", "",
           f"q = ({', '.join(f'{v:.1f}' for v in np.degrees(q_s))})°, ponta em "
           f"{np.round(fkine(q_s)[:3, 3], 3)} m, σ_min = {s_min:.1e}, colisão: "
           f"{', '.join(cont) if cont else 'nenhuma'}.", "",
           f"Direção perdida u_min = (v: {np.round(u[:3], 2)}, ω: {np.round(u[3:], 2)}): quase só "
           "velocidade linear em y, perpendicular ao plano do braço (o plano xz, com q1 = 0). "
           "A junta que faria esse movimento é a base (J1), mas o centro do punho (o ponto onde os "
           "eixos de J5 e J6 se cruzam) está exatamente sobre o eixo dela: girar a base não move "
           "esse ponto, e nenhuma outra junta consegue empurrá-lo para o lado.", ""]
    print("\n".join(md[-4:]))

    # varredura atravessando a singularidade
    q3s = np.linspace(q_s[2] - np.radians(25), q_s[2] + np.radians(25), 201)
    smins = []
    for q3 in q3s:
        qq = q_s.copy()
        qq[2] = q3
        smins.append(medidas(jacobiana(qq))[3])

    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    fig = plt.figure(figsize=(14, 5.5))
    ax_img = fig.add_subplot(1, 2, 1)
    try:
        import mujoco
        from simulacao.render import camera_livre, desenhar_esfera
        pose_ponta_simulador(modelo, dados, q_s)
        parc = fkine_cadeia(q_s)
        r = mujoco.Renderer(modelo, height=480, width=640)
        r.update_scene(dados, camera=camera_livre(lookat=(0.0, 0.0, 0.25), distancia=1.0,
                                                  azimute=210, elevacao=-15))
        cena = r.scene

        def linha(a, b, cor, largura=0.004):
            g = cena.geoms[cena.ngeom]
            mujoco.mjv_initGeom(g, mujoco.mjtGeom.mjGEOM_CAPSULE, np.zeros(3), np.zeros(3),
                                np.zeros(9), np.array(cor, float))
            mujoco.mjv_connector(g, mujoco.mjtGeom.mjGEOM_CAPSULE, largura, np.asarray(a, float),
                                 np.asarray(b, float))
            cena.ngeom += 1

        linha([0, 0, 0.0], [0, 0, 0.55], (1, 0.6, 0, 1))  # eixo de J1
        T4 = parc[4]
        z5 = T4[:3, :3] @ np.array(EIXOS[4][0], float)
        o5 = T4[:3, :3] @ np.array(EIXOS[4][1], float) + T4[:3, 3]
        linha(o5 - 0.2 * z5, o5 + 0.2 * z5, (0.6, 0.2, 1, 1))  # eixo de J5
        T5 = parc[5]
        z6 = T5[:3, :3] @ np.array(EIXOS[5][0], float)
        linha(o5 - 0.05 * z6, o5 + 0.2 * z6, (0.1, 0.8, 0.9, 1))  # eixo de J6 (passa por o5)
        desenhar_esfera(cena, o5, raio=0.014, cor=(1, 1, 0, 1))  # centro do punho, sobre o eixo de J1
        p = fkine(q_s)[:3, 3]
        g = cena.geoms[cena.ngeom]
        mujoco.mjv_initGeom(g, mujoco.mjtGeom.mjGEOM_ARROW, np.zeros(3), np.zeros(3), np.zeros(9),
                            np.array((1, 0.1, 0.1, 1), float))
        mujoco.mjv_connector(g, mujoco.mjtGeom.mjGEOM_ARROW, 0.01, p, p + 0.15 * u[:3] / np.linalg.norm(u[:3]))
        cena.ngeom += 1
        ax_img.imshow(r.render())
        r.close()
    except Exception as erro:
        ax_img.text(0.5, 0.5, f"imagem não gerada: {erro}", ha="center")
    ax_img.set_axis_off()
    ax_img.set_title("Singularidade de ombro: o centro do punho (amarelo), onde os eixos de J5 (roxo)\n"
                     "e J6 (ciano) se cruzam, está sobre o eixo de J1 (laranja). Seta: direção que some",
                     fontsize=9.5)

    ax = fig.add_subplot(1, 2, 2)
    ax.plot(np.degrees(q3s), smins, color="#2b5797")
    fo = [fator_ombro([q_s[0], q_s[1], q3, q_s[3], q_s[4], q_s[5]]) for q3 in q3s]
    raizes = [np.degrees(0.5 * (a + b)) for a, b, fa, fb in zip(q3s[:-1], q3s[1:], fo[:-1], fo[1:])
              if fa * fb < 0]
    for k, r3 in enumerate(raizes):
        ax.axvline(r3, color="r", ls="--", label="f_ombro = 0 (singular)" if k == 0 else None)
    ax.annotate("mostrada na imagem", (np.degrees(q_s[2]), 0.0), (np.degrees(q_s[2]) - 18, 0.012),
                arrowprops=dict(arrowstyle="->"))
    ax.set_xlabel("q3, cotovelo (graus)  [demais juntas fixas]")
    ax.set_ylabel("σ_min de J (m/rad ou rad/rad)")
    ax.set_title("σ_min variando o cotovelo: o centro do punho passa duas vezes sobre o eixo de J1")
    ax.grid(alpha=0.3); ax.legend()
    fig.suptitle("Parte C.2: uma singularidade do Z1 no simulador")
    fig.tight_layout(rect=(0, 0, 1, 0.94))
    fig.savefig(FIGURAS / "parte_c_singularidade.png", dpi=130)

    (FIGURAS / "parte_c_singularidades.md").write_text("\n".join(md) + "\n", encoding="utf-8")
    print(f"\nArquivos salvos em {FIGURAS}")


if __name__ == "__main__":
    main()
