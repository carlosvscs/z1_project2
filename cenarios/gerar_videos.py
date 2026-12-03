"""
Vídeos dos cenários: o robô rodando AO LADO dos gráficos, com um cursor de tempo.

Os vídeos são montados a partir dos CSV gravados pelos cenários (figuras/cenario*.csv):
os ângulos MEDIDOS em cada instante são recolocados no modelo e desenhados, então o robô do
vídeo é exatamente o da simulação. Rode antes os scripts dos cenários.

Saídas em videos/ (1280x720, 30 quadros/s):
  cenario1.mp4                  robô | q̇, |v|, erro, σ_min
  cenario2_pinv_vs_dls.mp4      pseudoinversa e DLS lado a lado | comparação embaixo
  cenario3.mp4                  robô e tubo na esteira | gráficos

Rodar (da pasta do projeto):  python cenarios/gerar_videos.py [1|2|3]   (sem número: os três)
"""

import csv
import sys
from pathlib import Path

import numpy as np

RAIZ = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(RAIZ))

import matplotlib  # noqa: E402

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import mujoco  # noqa: E402
from PIL import Image, ImageDraw, ImageFont  # noqa: E402

from simulacao.carregar import (ESTEIRA_TOPO, ESTEIRA_X, carregar_modelo_velocidade,  # noqa: E402
                                indices_juntas)
from simulacao.render import camera_livre  # noqa: E402

FIGURAS = RAIZ / "figuras"
VIDEOS = RAIZ / "videos"
FPS = 30
CORES = plt.rcParams["axes.prop_cycle"].by_key()["color"]


def fonte(tamanho):
    for nome in ("DejaVuSans.ttf", "arial.ttf", "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf",
                 "C:/Windows/Fonts/arial.ttf"):
        try:
            return ImageFont.truetype(nome, tamanho)
        except OSError:
            continue
    return ImageFont.load_default()


def ler_csv(caminho):
    with open(caminho, encoding="utf-8") as f:
        linhas = list(csv.DictReader(f))
    col = lambda nome: np.array([float(l[nome]) for l in linhas])  # noqa: E731
    d = {"t": col("t")}
    for nome in ("q", "qd", "qd_bruto"):
        d[nome] = np.stack([col(f"{nome}{i}") for i in range(1, 7)], axis=1)
    for nome in ("p", "p_d", "v", "v_d"):
        d[nome] = np.stack([col(f"{nome}_{e}") for e in "xyz"], axis=1)
    for nome in ("e_pos", "e_ori", "w", "sigma_min", "lam", "escala"):
        d[nome] = col(nome)
    return d


# ----------------------------------------------------------------------------- gráficos
class Grafico:
    """Figura estática desenhada uma vez; o cursor de tempo é pintado em cada quadro."""

    def __init__(self, fig, eixos, t0, t1):
        fig.canvas.draw()
        self.img = np.asarray(fig.canvas.buffer_rgba())[:, :, :3].copy()
        altura = self.img.shape[0]
        self.caixas = []
        for ax in eixos:
            bb = ax.get_window_extent()
            x0 = ax.transData.transform((t0, 0))[0]
            x1 = ax.transData.transform((t1, 0))[0]
            self.caixas.append((x0, x1, t0, t1, int(altura - bb.y1), int(altura - bb.y0)))
        plt.close(fig)

    def quadro(self, t):
        img = self.img.copy()
        for x0, x1, t0, t1, ya, yb in self.caixas:
            x = int(round(x0 + (x1 - x0) * (t - t0) / (t1 - t0)))
            img[ya:yb, max(x - 1, 0):x + 1] = (220, 30, 30)
        return img


def grafico_um(d, largura=640, altura=720, titulo=""):
    t = d["t"]
    fig, axs = plt.subplots(4, 1, figsize=(largura / 100, altura / 100), dpi=100, sharex=True)
    for i in range(6):
        axs[0].plot(t, np.degrees(d["qd"][:, i]), color=CORES[i], lw=1, label=f"J{i + 1}")
    for s in (1, -1):
        axs[0].axhline(180 * s, color="k", ls="--", lw=0.8)
    pico = np.degrees(np.abs(d["qd"]).max())
    axs[0].set_ylim(-max(pico * 1.2, 20), max(pico * 1.2, 20))
    axs[0].set_ylabel("q̇ (°/s)")
    axs[0].legend(ncol=6, fontsize=6.5, loc="upper center", frameon=False)
    axs[1].plot(t, np.linalg.norm(d["v_d"], axis=1), "k--", lw=1.3, label="desejada")
    axs[1].plot(t, np.linalg.norm(d["v"], axis=1), color=CORES[3], lw=1, label="medida")
    axs[1].set_ylabel("|v| (m/s)")
    axs[1].legend(fontsize=7, loc="upper right")
    axs[2].plot(t, 1000 * d["e_pos"], color=CORES[1], lw=1)
    axs[2].set_ylabel("erro (mm)")
    axs[3].plot(t, d["sigma_min"], color=CORES[5], lw=1)
    axs[3].set_ylabel("σ_min")
    axs[3].set_xlabel("tempo (s)")
    for a in axs:
        a.grid(alpha=0.3)
        a.tick_params(labelsize=7)
    fig.suptitle(titulo, fontsize=9)
    fig.tight_layout(rect=(0, 0, 1, 0.97))
    return Grafico(fig, axs, t[0], t[-1])


def grafico_comparacao(execucoes, largura=1280, altura=360):
    fig, axs = plt.subplots(1, 3, figsize=(largura / 100, altura / 100), dpi=100)
    t = execucoes[0][1]["t"]
    for k, (rotulo, d) in enumerate(execucoes):
        cor = CORES[k]
        axs[0].plot(d["t"], np.degrees(np.abs(d["qd_bruto"]).max(axis=1)), color=cor, lw=0.8, alpha=0.4)
        axs[0].plot(d["t"], np.degrees(np.abs(d["qd"]).max(axis=1)), color=cor, lw=1.3, label=rotulo)
        axs[1].plot(d["t"], 1000 * d["e_pos"], color=cor, lw=1.3, label=rotulo)
        axs[2].plot(d["t"], d["sigma_min"], color=cor, lw=1.3, label=rotulo)
    axs[0].axhline(180, color="k", ls="--", lw=0.8)
    axs[0].set_ylim(0, 260)
    axs[0].set_title("max |q̇| (°/s); claro = pedido por J#", fontsize=9)
    axs[1].set_title("erro de posição (mm)", fontsize=9)
    axs[2].set_title("σ_min", fontsize=9)
    for a in axs:
        a.grid(alpha=0.3)
        a.set_xlabel("tempo (s)", fontsize=8)
        a.tick_params(labelsize=7)
        a.legend(fontsize=7)
    fig.tight_layout()
    return Grafico(fig, axs, t[0], t[-1])


# ----------------------------------------------------------------------------- robô
class Desenhista:
    def __init__(self, largura, altura, camera, esteira=False):
        self.m, self.d = carregar_modelo_velocidade(esteira=esteira)
        self.qadr = indices_juntas(self.m)
        self.r = mujoco.Renderer(self.m, height=altura, width=largura)
        self.camera = camera

    def quadro(self, q, textos=(), tubo_y=None):
        self.d.qpos[self.qadr] = q
        if tubo_y is not None:
            self.d.mocap_pos[0] = (ESTEIRA_X, tubo_y, ESTEIRA_TOPO)
        mujoco.mj_forward(self.m, self.d)
        self.r.update_scene(self.d, camera=self.camera)
        img = Image.fromarray(self.r.render())
        if textos:
            dr = ImageDraw.Draw(img)
            f = fonte(17)
            altura_linha = 22
            dr.rectangle([0, 0, img.width, 8 + altura_linha * len(textos)], fill=(0, 0, 0))
            for k, txt in enumerate(textos):
                dr.text((10, 5 + altura_linha * k), txt, fill=(255, 255, 255), font=f)
        return np.asarray(img)

    def fechar(self):
        self.r.close()


def indices_quadros(t):
    return [int(np.searchsorted(t, tq)) for tq in np.arange(t[0], t[-1], 1.0 / FPS)]


def gravar(caminho, quadros):
    import imageio.v2 as imageio
    VIDEOS.mkdir(exist_ok=True)
    with imageio.get_writer(caminho, fps=FPS, codec="libx264", quality=8, macro_block_size=8) as w:
        for q in quadros:
            w.append_data(q)
    print(f"Vídeo salvo: {caminho}")


# ----------------------------------------------------------------------------- vídeos
def video_cenario1():
    d = ler_csv(FIGURAS / "cenario1.csv")
    g = grafico_um(d, titulo="Cenário 1: medido no simulador")
    rob = Desenhista(640, 720, camera_livre(lookat=(0.25, 0.0, 0.18), distancia=1.25, azimute=195, elevacao=-28))

    def quadros():
        for k in indices_quadros(d["t"]):
            t = d["t"][k]
            esq = rob.quadro(d["q"][k], [
                "Cenário 1: reta da estante até a centrífuga",
                "trapézio até 10 cm/s, ferramenta para baixo",
                f"t = {t:4.1f} s   |v| = {100 * np.linalg.norm(d['v'][k]):4.1f} cm/s   "
                f"erro = {1000 * d['e_pos'][k]:.2f} mm"])
            yield np.concatenate([esq, g.quadro(t)], axis=1)

    gravar(VIDEOS / "cenario1.mp4", quadros())
    rob.fechar()


def video_cenario2():
    pinv = ler_csv(FIGURAS / "cenario2_pinv.csv")
    dls = ler_csv(FIGURAS / "cenario2_dls.csv")
    g = grafico_comparacao([("pseudoinversa", pinv), ("DLS λ_max = 0,01", dls)])
    cam = camera_livre(lookat=(0.05, 0.0, 0.28), distancia=1.05, azimute=200, elevacao=-18)
    rob = Desenhista(640, 360, cam)

    def quadros():
        for k in indices_quadros(pinv["t"]):
            t = pinv["t"][k]
            a = rob.quadro(pinv["q"][k], [f"pseudoinversa   t = {t:4.1f} s",
                                          f"max |q̇| = {np.degrees(np.abs(pinv['qd'][k]).max()):5.0f}°/s   "
                                          f"erro = {1000 * pinv['e_pos'][k]:.1f} mm"])
            b = rob.quadro(dls["q"][k], [f"DLS (λ_max = 0,01)   λ = {dls['lam'][k]:.4f}",
                                         f"max |q̇| = {np.degrees(np.abs(dls['qd'][k]).max()):5.0f}°/s   "
                                         f"erro = {1000 * dls['e_pos'][k]:.1f} mm"])
            yield np.concatenate([np.concatenate([a, b], axis=1), g.quadro(t)], axis=0)

    gravar(VIDEOS / "cenario2_pinv_vs_dls.mp4", quadros())
    rob.fechar()


def video_cenario3():
    from cenarios.cenario3_esteira import V_ESTEIRA, Y_TUBO_INICIAL
    d = ler_csv(FIGURAS / "cenario3.csv")
    g = grafico_um(d, titulo="Cenário 3: medido no simulador")
    rob = Desenhista(640, 720, camera_livre(lookat=(0.3, 0.0, 0.15), distancia=1.3, azimute=200, elevacao=-25),
                     esteira=True)

    def quadros():
        for k in indices_quadros(d["t"]):
            t = d["t"][k]
            esq = rob.quadro(d["q"][k], [
                "Cenário 3: seguir o tubo na esteira (6 cm/s)",
                "espera, acompanha dentro da janela, para",
                f"t = {t:4.1f} s   erro = {1000 * d['e_pos'][k]:.2f} mm"],
                tubo_y=Y_TUBO_INICIAL - V_ESTEIRA * t)
            yield np.concatenate([esq, g.quadro(t)], axis=1)

    gravar(VIDEOS / "cenario3.mp4", quadros())
    rob.fechar()


if __name__ == "__main__":
    escolha = sys.argv[1:] or ["1", "2", "3"]
    for c in escolha:
        {"1": video_cenario1, "2": video_cenario2, "3": video_cenario3}[c]()
