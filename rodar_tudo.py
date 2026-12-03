"""
Roda todas as partes do Projeto 2, na ordem, e gera todas as figuras, tabelas, CSV e vídeos.

    python rodar_tudo.py              tudo (cerca de 35 a 40 minutos)
    python rodar_tudo.py --sem-videos tudo menos os vídeos (cerca de 33 minutos)

Cada script também pode ser rodado sozinho (ver README.md).
"""

import subprocess
import sys
import time
from pathlib import Path

RAIZ = Path(__file__).resolve().parent
ETAPAS = [
    ("Parte A: cinemática direta x MuJoCo", "testes/validar_fkine.py"),
    ("Parte B: ida e volta da IK", "testes/teste_ida_volta_ik.py"),
    ("Parte B: múltiplas soluções e falhas", "testes/demonstrar_ik.py"),
    ("Parte C: jacobiana x diferenças finitas", "testes/teste_jacobiana.py"),
    ("Parte C: singularidades", "testes/analise_singularidades.py"),
    ("Parte C: manipulabilidade", "testes/manipulabilidade.py"),
    ("Parte D: motores em modo velocidade", "testes/teste_controle_velocidade.py"),
    ("Cenário 1: reta trapezoidal", "cenarios/cenario1_reta.py"),
    ("Cenário 2: perto da singularidade", "cenarios/cenario2_singularidade.py"),
    ("Cenário 3: tubo na esteira", "cenarios/cenario3_esteira.py"),
    ("Vídeos dos cenários", "cenarios/gerar_videos.py"),
]


def main():
    etapas = [e for e in ETAPAS if not ("--sem-videos" in sys.argv and "videos" in e[1])]
    inicio = time.time()
    for k, (nome, script) in enumerate(etapas, 1):
        print(f"\n===== [{k}/{len(etapas)}] {nome}  ({script}) =====", flush=True)
        t0 = time.time()
        r = subprocess.run([sys.executable, str(RAIZ / script)], cwd=RAIZ)
        if r.returncode != 0:
            print(f"ERRO em {script} (código {r.returncode}). Parando.")
            sys.exit(r.returncode)
        print(f"----- ok em {time.time() - t0:.0f} s")
    print(f"\nTudo pronto em {(time.time() - inicio) / 60:.1f} min. Resultados em figuras/ e videos/.")


if __name__ == "__main__":
    main()
