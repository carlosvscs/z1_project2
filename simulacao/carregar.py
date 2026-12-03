"""
Carrega a cena do Projeto 1 (bancada de laboratório + Unitree Z1) no MuJoCo.

O z1.xml continua exatamente como veio do MuJoCo Menagerie. As mudanças que o
Projeto 2 precisa são feitas por código, com o MjSpec, na hora de carregar:

  - um "site" chamado "ponta" no link06, 5,1 cm à frente da origem dele
    (centro da face do último elo). É a pose do efetuador lida no simulador.

Para a Parte D, carregar_modelo_velocidade() troca os atuadores de posição do
Menagerie por atuadores de VELOCIDADE e liga a compensação de gravidade:

  - cada motor passa a fazer torque = kv * (q_ponto_comando - q_ponto), ou seja, o
    comando (data.ctrl) é a velocidade desejada da junta, em rad/s;
  - o comando é limitado a ±180°/s (folha de dados) e o torque continua limitado
    a ±30 N·m (±60 no ombro), como no z1.xml;
  - gravcomp = 1 nos corpos do robô, com actgravcomp nas juntas: o torque que segura
    o peso do braço sai dos próprios motores (e conta no limite de torque), como num
    controlador real com compensação de gravidade.
"""

from pathlib import Path

import mujoco

PASTA = Path(__file__).resolve().parent
ARQUIVO_CENA = PASTA / "bancada_laboratorio.xml"

NOMES_JUNTAS = ["joint1", "joint2", "joint3", "joint4", "joint5", "joint6"]
DESLOC_PONTA = [0.051, 0.0, 0.0]  # no referencial do link06, em metros


def carregar_spec():
    """Lê a cena e acrescenta o site da ponta (sem tocar nos arquivos XML)."""
    spec = mujoco.MjSpec.from_file(str(ARQUIVO_CENA))
    spec.body("link06").add_site(name="ponta", pos=DESLOC_PONTA, size=[0.004, 0, 0])
    return spec


KV_VELOCIDADE = 100.0  # N·m·s/rad: ganho do laço interno de velocidade de cada motor
VEL_MAX = 3.14159265   # rad/s = 180 graus/s (folha de dados do Z1)
CORPOS_ROBO = ["link00", "link01", "link02", "link03", "link04", "link05", "link06"]


ESTEIRA_X = 0.46        # m: eixo da esteira (paralela a y, na frente da estante e da centrífuga)
ESTEIRA_TOPO = 0.03     # m: altura da superfície da esteira
TUBO_ALTURA = 0.106     # m: do fundo do tubo ao topo da tampa


def acrescentar_esteira(spec):
    """Esteira na frente do robô e um tubo de amostra que anda sobre ela.

    O tubo é um corpo "mocap": o código define a posição dele a cada passo
    (data.mocap_pos), como se a esteira o carregasse. Ele é só visual (não colide).
    """
    wb = spec.worldbody
    wb.add_geom(name="esteira", type=mujoco.mjtGeom.mjGEOM_BOX, size=[0.025, 0.78, ESTEIRA_TOPO / 2],
                pos=[ESTEIRA_X, 0, ESTEIRA_TOPO / 2], rgba=[0.18, 0.18, 0.2, 1])
    for y in (-0.78, 0.78):
        wb.add_geom(type=mujoco.mjtGeom.mjGEOM_CYLINDER, size=[ESTEIRA_TOPO / 2 + 0.002, 0.03],
                    pos=[ESTEIRA_X, y, ESTEIRA_TOPO / 2], euler=[0, 1.5708, 0], rgba=[0.5, 0.5, 0.5, 1],
                    contype=0, conaffinity=0)
    tubo = wb.add_body(name="tubo_esteira", mocap=True, pos=[ESTEIRA_X, 0.4, ESTEIRA_TOPO])
    tubo.add_geom(type=mujoco.mjtGeom.mjGEOM_CYLINDER, size=[0.008, 0.045], pos=[0, 0, 0.045],
                  rgba=[0.85, 0.9, 0.95, 0.6], contype=0, conaffinity=0)
    tubo.add_geom(type=mujoco.mjtGeom.mjGEOM_CYLINDER, size=[0.0095, 0.008], pos=[0, 0, 0.098],
                  rgba=[0.1, 0.75, 0.2, 1], contype=0, conaffinity=0)


def carregar_modelo_velocidade(kv=KV_VELOCIDADE, esteira=False):
    """Modelo com motores em MODO VELOCIDADE e compensação de gravidade."""
    spec = carregar_spec()
    if esteira:
        acrescentar_esteira(spec)
    for atuador in spec.actuators:
        atuador.set_to_velocity(kv=kv)
        atuador.ctrlrange = [-VEL_MAX, VEL_MAX]
        atuador.ctrllimited = True
    for nome in CORPOS_ROBO:
        spec.body(nome).gravcomp = 1.0
    for nome in NOMES_JUNTAS:
        spec.joint(nome).actgravcomp = True
    modelo = spec.compile()
    return modelo, mujoco.MjData(modelo)


def carregar_modelo():
    """Devolve (modelo, dados) prontos para uso."""
    modelo = carregar_spec().compile()
    dados = mujoco.MjData(modelo)
    return modelo, dados


def indices_juntas(modelo):
    """Posição de cada junta no vetor qpos (busca pelo nome, como no Projeto 1)."""
    return [modelo.joint(n).qposadr[0] for n in NOMES_JUNTAS]


def pose_ponta_simulador(modelo, dados, q):
    """Coloca o robô na configuração q (rad) e lê a pose da ponta no MuJoCo.

    Devolve a matriz homogênea 4x4. Só cinemática (mj_forward): o tempo não anda.
    """
    import numpy as np

    dados.qpos[indices_juntas(modelo)] = q
    mujoco.mj_forward(modelo, dados)
    sid = modelo.site("ponta").id
    T = np.eye(4)
    T[:3, :3] = dados.site_xmat[sid].reshape(3, 3)
    T[:3, 3] = dados.site_xpos[sid]
    return T


def contatos(modelo, dados, q):
    """Pares de geometrias que se atravessam com o robô na configuração q (só geometria).

    Lista vazia = configuração livre de colisão. Mesma ideia do varrer_juntas.py do
    Projeto 1: os objetos do laboratório estão todos presos ao mundo, então qualquer
    contato encontrado envolve o robô.
    """
    dados.qpos[indices_juntas(modelo)] = q
    mujoco.mj_forward(modelo, dados)
    pares = []
    for c in dados.contact[: dados.ncon]:
        if c.dist < 0:
            n1 = modelo.geom(c.geom1).name or modelo.body(modelo.geom_bodyid[c.geom1]).name
            n2 = modelo.geom(c.geom2).name or modelo.body(modelo.geom_bodyid[c.geom2]).name
            pares.append(f"{n1} x {n2}")
    return pares
