"""
Controle de velocidade por resolved-rate em malha fechada (Parte D).

A cada passo de 2 ms:
    1. lê do simulador q e q_ponto (sensores das juntas)
    2. x = fkine(q);  e = [p_d - p ; log(R_d R^T)]
    3. q_ponto_cmd = J#(q) (x_ponto_d + K e)        J# = inversa, pseudoinversa ou DLS
    4. aplica os limites reais (velocidade e posição de junta)
    5. escreve q_ponto_cmd em data.ctrl (motores em MODO VELOCIDADE) e chama mj_step
    6. registra o que foi MEDIDO no simulador (pose e velocidade do site da ponta)

Tratamento de limites:
  - aceleração: a variação do comando entre dois passos é limitada a ACEL_MAX, como nos
    perfis de aceleração dos acionamentos reais. Sem isso, um salto de comando (por exemplo,
    a pseudoinversa perto da singularidade) pediria um torque acima de 30 N·m; com o torque
    saturado, o atuador de velocidade com o integrador implícito do MuJoCo oscila
    (testado em testes/teste_controle_velocidade.py);
  - velocidade: se alguma junta passaria de 180°/s, o vetor q_ponto inteiro é ESCALONADO
    pelo mesmo fator (a ponta continua na mesma direção, só mais devagar);
  - posição: se uma junta está a menos de MARGEM do limite e o comando a empurraria para
    fora, a velocidade dessa junta é ZERADA (a junta para no limite).
Cada intervenção fica registrada para marcar nos gráficos.
"""

import csv
from dataclasses import dataclass, field

import mujoco
import numpy as np

from cinematica.diferencial import lambda_adaptativo, medidas
from cinematica.fk import fkine
from cinematica.ik import erro_pose, ikine
from cinematica.jacobiana import jacobiana
from cinematica.z1_parametros import LIMITES_USADOS, VEL_MAX_REAL
from simulacao.carregar import carregar_modelo_velocidade, indices_juntas

MARGEM_LIMITE = np.radians(2.0)
ACEL_MAX = 15.0  # rad/s²: aceleração máxima do comando de cada junta


# ----------------------------------------------------------------------------- trajetórias
def perfil_trapezoidal(distancia, v_max, a_max):
    """Perfil de velocidade trapezoidal (ou triangular, se não der tempo de chegar a v_max).

    Devolve (duracao, f) com f(t) -> (s, s_ponto): distância percorrida e velocidade.
    """
    t_acel = v_max / a_max
    if a_max * t_acel**2 >= distancia:          # triangular
        t_acel = np.sqrt(distancia / a_max)
        v_pico, t_const = a_max * t_acel, 0.0
    else:
        v_pico, t_const = v_max, (distancia - a_max * t_acel**2) / v_max
    duracao = 2 * t_acel + t_const

    def f(t):
        t = np.clip(t, 0.0, duracao)
        if t < t_acel:
            return 0.5 * a_max * t**2, a_max * t
        if t < t_acel + t_const:
            return 0.5 * a_max * t_acel**2 + v_pico * (t - t_acel), v_pico
        tr = duracao - t
        return distancia - 0.5 * a_max * tr**2, a_max * tr

    return duracao, f


def reta(p0, p1, R, v_max, a_max):
    """Ponta em linha reta de p0 a p1, orientação fixa R, perfil trapezoidal.

    Devolve (duracao, traj) com traj(t) -> (p_d, R_d, v_d, w_d).
    """
    p0, p1 = np.asarray(p0, float), np.asarray(p1, float)
    L = np.linalg.norm(p1 - p0)
    direcao = (p1 - p0) / L
    duracao, perfil = perfil_trapezoidal(L, v_max, a_max)

    def traj(t):
        s, sd = perfil(t)
        return p0 + s * direcao, R, sd * direcao, np.zeros(3)

    return duracao, traj


# ----------------------------------------------------------------------------- controle
@dataclass
class Config:
    metodo: str = "dls"           # "inversa", "pinv" ou "dls"
    K: float = 10.0               # ganho de realimentação (1/s); estável se K·dt < 2
    lam_fixo: float = None        # λ fixo para DLS (None = adaptativo por σ_min)
    lam_max: float = 0.04         # λ adaptativo: valor máximo
    sigma_alerta: float = 0.04    # λ adaptativo: σ_min abaixo do qual o amortecimento entra
    limitar: bool = True          # aplicar limites de velocidade e posição
    feedforward: bool = True      # usar x_ponto_d na lei de controle (False: só K·e)


@dataclass
class Registro:
    t: list = field(default_factory=list)
    q: list = field(default_factory=list)          # medido (rad)
    qd: list = field(default_factory=list)         # medido (rad/s)
    qd_cmd: list = field(default_factory=list)     # comandado (rad/s), já com os limites
    qd_bruto: list = field(default_factory=list)   # o que J# pediu, antes dos limites (rad/s)
    p_d: list = field(default_factory=list)        # desejado (m)
    p: list = field(default_factory=list)          # medido: site da ponta no MuJoCo (m)
    v_d: list = field(default_factory=list)        # velocidade linear desejada (m/s)
    v: list = field(default_factory=list)          # medida: velocidade do site (m/s)
    e_pos: list = field(default_factory=list)      # |p_d - p| (m)
    e_ori: list = field(default_factory=list)      # ângulo de R_d^T R (rad)
    w: list = field(default_factory=list)          # manipulabilidade de J (6x6)
    sigma_min: list = field(default_factory=list)
    lam: list = field(default_factory=list)
    escala: list = field(default_factory=list)     # fator de escalonamento de velocidade (1 = nenhum)
    acel_limitada: list = field(default_factory=list)  # 1 se o limite de aceleração atuou
    torque: list = field(default_factory=list)     # torque total de cada motor (N·m), com a gravidade
    juntas_paradas: list = field(default_factory=list)  # quantas juntas zeradas por limite

    def arrays(self):
        return {k: np.array(v) for k, v in self.__dict__.items()}


def inversa_generalizada(J, cfg, sigma_min):
    if cfg.metodo == "inversa":
        return np.linalg.inv(J), 0.0
    if cfg.metodo == "pinv":
        return np.linalg.pinv(J), 0.0
    lam = cfg.lam_fixo if cfg.lam_fixo is not None else lambda_adaptativo(
        sigma_min, cfg.sigma_alerta, cfg.lam_max)
    return J.T @ np.linalg.inv(J @ J.T + lam**2 * np.eye(J.shape[0])), lam


def aplicar_limites(q, qd_cmd):
    """Limites reais: posição (zera a junta que sairia) e velocidade (escalona tudo)."""
    qd = qd_cmd.copy()
    paradas = 0
    for i in range(6):
        lo, hi = LIMITES_USADOS[i]
        if (q[i] <= lo + MARGEM_LIMITE and qd[i] < 0) or (q[i] >= hi - MARGEM_LIMITE and qd[i] > 0):
            qd[i] = 0.0
            paradas += 1
    fator = np.max(np.abs(qd) / VEL_MAX_REAL)
    escala = 1.0 / fator if fator > 1.0 else 1.0
    return qd * escala, escala, paradas


class Simulacao:
    """Robô em modo velocidade + laço resolved-rate + registro."""

    def __init__(self, q_inicial, cfg=None, gravar=None, camera=None, fps=30, esteira=False,
                 ao_passo=None):
        """ao_passo(t, modelo, dados): chamada antes de cada passo (por exemplo, mover o tubo)."""
        cfg = cfg or Config()
        self.m, self.d = carregar_modelo_velocidade(esteira=esteira)
        self.ao_passo = ao_passo
        self.qadr = indices_juntas(self.m)
        self.dofadr = [self.m.joint(n).dofadr[0] for n in
                       ["joint1", "joint2", "joint3", "joint4", "joint5", "joint6"]]
        self.site = self.m.site("ponta").id
        self.cfg = cfg
        self.d.qpos[self.qadr] = q_inicial
        mujoco.mj_forward(self.m, self.d)
        self.reg = Registro()
        self.dt = self.m.opt.timestep
        # vídeo opcional
        self.quadros, self.fps, self.camera = [], fps, camera
        self.renderer = mujoco.Renderer(self.m, height=480, width=640) if gravar else None
        self.proximo_quadro = 0.0
        self.qd_cmd_anterior = np.zeros(6)

    def estado(self):
        return self.d.qpos[self.qadr].copy(), self.d.qvel[self.dofadr].copy()

    def pose_medida(self):
        T = np.eye(4)
        T[:3, :3] = self.d.site_xmat[self.site].reshape(3, 3)
        T[:3, 3] = self.d.site_xpos[self.site]
        return T

    def velocidade_medida(self):
        vel = np.zeros(6)  # [omega; v] no referencial do mundo
        mujoco.mj_objectVelocity(self.m, self.d, mujoco.mjtObj.mjOBJ_SITE, self.site, vel, 0)
        return vel[3:], vel[:3]

    def passo(self, t, traj):
        p_d, R_d, v_d, w_d = traj(t)
        T_d = np.eye(4)
        T_d[:3, :3], T_d[:3, 3] = R_d, p_d
        q, qd = self.estado()
        J = jacobiana(q)
        _, w, _, s_min = medidas(J)
        e = erro_pose(T_d, fkine(q))
        Jinv, lam = inversa_generalizada(J, self.cfg, s_min)
        x_ponto_d = np.r_[v_d, w_d] if self.cfg.feedforward else np.zeros(6)
        qd_cmd = Jinv @ (x_ponto_d + self.cfg.K * e)
        qd_bruto = qd_cmd.copy()
        if self.cfg.limitar:
            qd_cmd, escala, paradas = aplicar_limites(q, qd_cmd)
            passo_max = ACEL_MAX * self.dt
            limitado = np.clip(qd_cmd, self.qd_cmd_anterior - passo_max, self.qd_cmd_anterior + passo_max)
            acel = bool(np.any(np.abs(limitado - qd_cmd) > 1e-12))
            qd_cmd = limitado
        else:
            escala, paradas, acel = 1.0, 0, False
        self.qd_cmd_anterior = qd_cmd.copy()
        self.d.ctrl[:] = qd_cmd
        if self.ao_passo is not None:
            self.ao_passo(t, self.m, self.d)
        # registro (antes do passo: tudo no mesmo instante t)
        T_med = self.pose_medida()
        v_med, _ = self.velocidade_medida()
        r = self.reg
        r.t.append(t); r.q.append(q); r.qd.append(qd); r.qd_cmd.append(qd_cmd); r.qd_bruto.append(qd_bruto)
        r.p_d.append(p_d); r.p.append(T_med[:3, 3]); r.v_d.append(v_d); r.v.append(v_med)
        r.e_pos.append(np.linalg.norm(p_d - T_med[:3, 3]))
        r.e_ori.append(np.linalg.norm(erro_pose(T_d, T_med)[3:]))
        r.w.append(w); r.sigma_min.append(s_min); r.lam.append(lam)
        r.escala.append(escala); r.juntas_paradas.append(paradas)
        r.acel_limitada.append(float(acel)); r.torque.append(self.d.qfrc_actuator[self.dofadr].copy())  # inclui a compensação de gravidade
        mujoco.mj_step(self.m, self.d)
        if self.renderer is not None and self.d.time >= self.proximo_quadro:
            self.proximo_quadro += 1.0 / self.fps
            self.renderer.update_scene(self.d, camera=self.camera)
            self.quadros.append(self.renderer.render())

    def rodar(self, traj, duracao):
        n = int(round(duracao / self.dt))
        for k in range(n):
            self.passo(k * self.dt, traj)
        if self.renderer is not None:
            self.renderer.close()
        return self.reg.arrays()


def q_inicial_para(traj, q_chute):
    """Configuração inicial: IK da primeira pose da trajetória, perto de q_chute."""
    p, R, _, _ = traj(0.0)
    T = np.eye(4)
    T[:3, :3], T[:3, 3] = R, p
    return ikine(T, q_atual=q_chute).q


def salvar_csv(dados, caminho):
    colunas = [("t", None)]
    for nome, n in [("q", 6), ("qd", 6), ("qd_cmd", 6), ("qd_bruto", 6), ("p_d", 3), ("p", 3), ("v_d", 3), ("v", 3)]:
        colunas += [(f"{nome}{i + 1}" if n == 6 else f"{nome}_{'xyz'[i]}", (nome, i)) for i in range(n)]
    colunas += [(k, None) for k in ["e_pos", "e_ori", "w", "sigma_min", "lam", "escala", "juntas_paradas",
                                    "acel_limitada"]]
    colunas += [(f"torque{i + 1}", ("torque", i)) for i in range(6)]
    with open(caminho, "w", newline="", encoding="utf-8") as f:
        wr = csv.writer(f)
        wr.writerow([c for c, _ in colunas])
        for k in range(len(dados["t"])):
            linha = []
            for c, ref in colunas:
                if ref is None:
                    linha.append(f"{dados[c][k]:.6g}")
                else:
                    linha.append(f"{dados[ref[0]][k][ref[1]]:.6g}")
            wr.writerow(linha)
