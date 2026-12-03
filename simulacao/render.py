"""
Renderização fora da tela (imagens para figuras e vídeos).

desenhar_eixos() acrescenta à cena três setas (x vermelho, y verde, z azul) numa
pose calculada pelo nosso código. Serve para conferir, na imagem, se a pose
calculada coincide com a ponta do robô desenhado pelo MuJoCo.
"""

import mujoco
import numpy as np

CORES_EIXOS = [(1, 0.15, 0.15, 1), (0.1, 0.8, 0.1, 1), (0.15, 0.35, 1, 1)]


def camera_livre(lookat=(0.0, 0.0, 0.38), distancia=1.3, azimute=150, elevacao=-20):
    cam = mujoco.MjvCamera()
    cam.lookat[:] = lookat
    cam.distance = distancia
    cam.azimuth = azimute
    cam.elevation = elevacao
    return cam


def desenhar_eixos(cena, T, comprimento=0.13, largura=0.009):
    """Três setas com origem em T[:3, 3], ao longo das colunas de T[:3, :3]."""
    origem = T[:3, 3]
    for k in range(3):
        if cena.ngeom >= cena.maxgeom:
            return
        g = cena.geoms[cena.ngeom]
        mujoco.mjv_initGeom(g, mujoco.mjtGeom.mjGEOM_ARROW, np.zeros(3), np.zeros(3),
                            np.zeros(9), np.array(CORES_EIXOS[k], float))
        mujoco.mjv_connector(g, mujoco.mjtGeom.mjGEOM_ARROW, largura,
                             origem, origem + comprimento * T[:3, k])
        cena.ngeom += 1


def desenhar_esfera(cena, centro, raio=0.01, cor=(1, 0.8, 0, 0.8)):
    if cena.ngeom >= cena.maxgeom:
        return
    g = cena.geoms[cena.ngeom]
    mujoco.mjv_initGeom(g, mujoco.mjtGeom.mjGEOM_SPHERE, np.array([raio, 0, 0]),
                        np.asarray(centro, float), np.eye(3).ravel(), np.array(cor, float))
    cena.ngeom += 1


def renderizar(modelo, dados, camera, poses_extras=(), largura=640, altura=480):
    """Imagem RGB (numpy) da cena, com eixos nas poses de poses_extras."""
    r = mujoco.Renderer(modelo, height=altura, width=largura)
    try:
        r.update_scene(dados, camera=camera)
        for T in poses_extras:
            desenhar_eixos(r.scene, T)
        return r.render()
    finally:
        r.close()
