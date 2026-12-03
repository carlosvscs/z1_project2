# Unitree Z1: cinemática e controle de velocidade (MuJoCo)

ECOM062 Robótica, IC/UFAL, 2026.2, Projeto 2. Aluno: Carlos Vinícius.

Continuação do Projeto 1: o mesmo **Unitree Z1** (braço de 6 juntas de rotação) na bancada de
laboratório de análises clínicas. Aqui o robô ganha cinemática direta, inversa e diferencial, e
as juntas passam a ser comandadas **por velocidade**, a partir de tarefas descritas no espaço da
ferramenta (resolved-rate em malha fechada).

- **Relatório** (3 páginas): [`RELATORIO.pdf`](RELATORIO.pdf)
- **Diário de IA**: [`IA.md`](IA.md)
- **Notas técnicas completas** (todas as tabelas e decisões): [`docs/NOTAS_TECNICAS.md`](docs/NOTAS_TECNICAS.md)
- **Vídeo**: [pasta no Google Drive](https://drive.google.com/drive/folders/17SKavSmxex7x6kZ22ZZKSDj24HV_RViO)

## Simulador e versões

| Item | Versão |
|---|---|
| Simulador | MuJoCo 3.17.0 |
| Python | 3.12 (64 bits) |
| Bibliotecas | numpy 2.5.4, matplotlib 3.11.2, scipy 1.18.1, sympy 1.14.0, pillow 13.0.0, imageio 2.38.1 (versões exatas no `requirements.txt`) |
| Robô | `unitree_z1` do MuJoCo Menagerie, `simulacao/z1.xml` **sem alterações** (licença BSD) |

## Instalação (Windows, PowerShell)

Pré-requisito: Python 3.12 de 64 bits, numa pasta **sem acentos** no caminho.

```powershell
py -3.12 -m venv .venv
.venv\Scripts\activate
python -m pip install -r requirements.txt
```

Se o PowerShell bloquear o `activate`: `Set-ExecutionPolicy -Scope CurrentUser RemoteSigned`.

## Como rodar

Tudo de uma vez (gera todas as figuras, tabelas, CSV e vídeos). Leva **cerca de 35 a 40 minutos**
(testado no Windows: 36 min), e quase todo esse tempo é o teste de ida e volta da IK. Durante
esse teste o terminal pode ficar vários minutos sem imprimir nada: é normal, não travou.

```powershell
python rodar_tudo.py                 # ou: python rodar_tudo.py --sem-videos (cerca de 33 min)
```

Ou cada parte separadamente (sempre da pasta do projeto):

| Comando | O que faz | Saídas em `figuras/` |
|---|---|---|
| `python testes\validar_fkine.py` | A: fkine × pose da ponta no MuJoCo, 18 configurações | `parte_a_*` |
| `python testes\teste_ida_volta_ik.py` | B: ida e volta da IK, 150 amostras (20 a 25 min: nas amostras em que a busca a partir de home falha, a ikine tenta várias sementes) | `parte_b_ida_volta*`, `parte_b_tabela.md` |
| `python testes\demonstrar_ik.py` | B: múltiplas soluções no simulador e casos de falha (cerca de 4 min) | `parte_b_solucoes.png`, `parte_b_casos.md` |
| `python testes\teste_jacobiana.py` | C: J × diferenças finitas × `mj_jacSite` | `parte_c_jacobiana*` |
| `python testes\analise_singularidades.py` | C: det J, classificação, singularidade no simulador (`--simbolico` refaz no sympy) | `parte_c_singularidade*` |
| `python testes\manipulabilidade.py` | C: mapa de w e elipsoides | `parte_c_mapa_w*`, `parte_c_elipsoides*` |
| `python testes\teste_controle_velocidade.py` | D: motores em modo velocidade e laço de controle | `etapa4_*` |
| `python cenarios\cenario1_reta.py` | Cenário 1: reta com perfil trapezoidal | `cenario1*` |
| `python cenarios\cenario2_singularidade.py` | Cenário 2: pseudoinversa × DLS perto da singularidade | `cenario2*` |
| `python cenarios\cenario3_esteira.py` | Cenário 3: seguir o tubo na esteira | `cenario3*` |
| `python cenarios\gerar_videos.py` | vídeos dos cenários com os gráficos ao lado | `videos/*.mp4` |

## Estrutura

```
cinematica/   lie.py           exponenciais e logaritmo de rotação
              z1_parametros.py eixos do PoE (tirados à mão do z1.xml), limites reais
              fk.py            fkine (produto de exponenciais)
              ik.py            ikine numérica (DLS), múltiplas soluções, falhas
              jacobiana.py     jacobiana geométrica 6x6
              diferencial.py   det J fechado, w, κ, σ_min, pseudoinversa, λ adaptativo
simulacao/    cena do Projeto 1 + carregar.py (site da ponta, motores em velocidade,
              gravidade, esteira) e render.py
testes/       Partes A, B e C e o teste dos motores
cenarios/     controle_velocidade.py (laço resolved-rate), graficos.py, os 3 cenários
              e gerar_videos.py
figuras/      gráficos (PNG), tabelas (MD) e dados (CSV)
videos/       vídeos dos cenários (não versionados; gerados por gerar_videos.py)
docs/         notas técnicas completas
```

## Resultados em uma tabela

| Parte | Resultado principal |
|---|---|
| A. Cinemática direta (PoE, referencial espacial) | erro máximo × MuJoCo: da ordem de 10⁻¹³ mm e 10⁻¹⁴° em 18 configurações (2,5×10⁻¹³ mm e 3×10⁻¹⁴° no último teste; o valor exato varia com a máquina, por arredondamento) |
| B. Cinemática inversa (numérica, DLS) | ida e volta: 100% de sucesso em 150 amostras, erro < 0,001 mm; até 8 soluções sem limites, no máximo 2 com os limites do Z1 |
| C. Jacobiana | diferenças finitas: 2×10⁻¹⁰; `mj_jacSite`: 1×10⁻¹⁵ |
| C. Singularidades | det J = 7/2e7 · (57 cos q3 − 218 sen q3) · f_ombro(q2, q3, q4) · cos q5; só a de ombro é alcançável (a de cotovelo esticado fica 0,35° além do limite) |
| D. Cenário 1 (reta, 10 cm/s) | erro máximo 0,8 mm, orientação 0,1° |
| D. Cenário 2 (perto da singularidade) | pseudoinversa pede 211°/s (o escalonamento a salva); DLS λ = 0,01 pede 175°/s, erro 4,8 mm; λ = 0,03 trava o robô |
| D. Cenário 3 (tubo na esteira) | erro 0,7 mm com alimentação direta × 6,7 mm sem; janela alcançável de 34 cm, limitada pelo punho 1 |

## Decisões principais

- **Modo velocidade sem alterar o `z1.xml`:** `simulacao/carregar.py` troca, por código (MjSpec),
  os atuadores de posição do Menagerie por atuadores de velocidade (torque = kv·(q̇_cmd − q̇),
  kv = 100), com comando limitado a ±180°/s, torque a ±30 N·m (±60 no ombro) e compensação de
  gravidade feita pelos próprios motores (`gravcomp` + `actgravcomp`).
- **Limites reais:** posição pelo mais restritivo entre modelo e folha de dados (J2 0–170°,
  J4 ±80°, J5 ±77°); a junta que sairia do limite para; se alguma passaria de 180°/s, o vetor q̇
  inteiro é escalonado; a aceleração do comando é limitada a 15 rad/s² (sem isso, o torque
  satura e as juntas do punho oscilam na simulação).
- **Tudo medido no simulador:** q, q̇, pose e velocidade do site da ponta e torques, a cada 2 ms.
