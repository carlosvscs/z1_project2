# Notas técnicas completas: Unitree Z1, cinemática e controle de velocidade

ECOM062 Robótica, IC/UFAL, 2026.2, Projeto 2. Aluno: Carlos Vinícius.

Continuação do Projeto 1: o mesmo **Unitree Z1** (6 juntas de rotação) na bancada de
laboratório de análises, agora com cinemática direta, inversa e diferencial e com as juntas
comandadas por velocidade em tarefas descritas no espaço da ferramenta.

> preenchidas nas etapas seguintes.

## Instalação (Windows, PowerShell)

Pré-requisito: Python 3.12 de 64 bits, numa pasta sem acentos no caminho.

```powershell
py -3.12 -m venv .venv
.venv\Scripts\activate
python -m pip install -r requirements.txt
```

## Estrutura

```
cinematica/   lie.py (exponenciais), z1_parametros.py (eixos e limites), fk.py (fkine),
              jacobiana.py (J geométrica), ik.py (ikine), diferencial.py (det J, w, κ, DLS)
simulacao/    cena do Projeto 1 (z1.xml sem alterações) + carregar.py e render.py
testes/       validar_fkine.py (A), teste_ida_volta_ik.py e demonstrar_ik.py (B),
              teste_jacobiana.py, analise_singularidades.py e manipulabilidade.py (C),
              teste_controle_velocidade.py (base da D)
cenarios/     controle_velocidade.py (laço resolved-rate), graficos.py (figuras de 3 painéis),
              cenario1_reta.py, cenario2_singularidade.py, cenario3_esteira.py
figuras/      gráficos (PNG) e dados (CSV)
IA.md         diário de uso de IA
```

## Como rodar

```powershell
python testes\validar_fkine.py        # Parte A: fkine x MuJoCo, tabela e figuras
python testes\teste_ida_volta_ik.py   # Parte B: ida e volta com 150 amostras (20 a 25 min)
python testes\demonstrar_ik.py        # Parte B: múltiplas soluções e casos de falha
python testes\teste_jacobiana.py      # Parte C: J x diferenças finitas x MuJoCo
python testes\analise_singularidades.py  # Parte C: det J, classificação, figura (--simbolico refaz no sympy)
python testes\manipulabilidade.py     # Parte C: mapa de w e elipsoides (cerca de 1 min)
python testes\teste_controle_velocidade.py  # Parte D: motores em modo velocidade e laço de controle
python cenarios\cenario1_reta.py           # Cenário 1: reta trapezoidal (e variante no limite do punho)
python cenarios\cenario2_singularidade.py  # Cenário 2: pseudoinversa x DLS perto da singularidade
python cenarios\cenario3_esteira.py        # Cenário 3: seguir o tubo na esteira (cerca de 1 min)
```

## Parte A: cinemática direta

**Convenção: produto de exponenciais (PoE), referencial espacial** (Lynch & Park, cap. 4):

T(q) = e^([S1] q1) · e^([S2] q2) · … · e^([S6] q6) · M

Na configuração zero do `z1.xml` todos os referenciais estão alinhados com o mundo, então
cada eixo de parafuso sai direto das posições dos corpos no arquivo. Para uma junta de rotação
com eixo ω passando pelo ponto p, S = (ω, −ω × p).

| Junta | Eixo ω | Ponto p no eixo (m) | S = (ω, v) |
|---|---|---|---|
| J1 base | z | (0, 0, 0,0585) | (0, 0, 1, 0, 0, 0) |
| J2 ombro | y | (0, 0, 0,1035) | (0, 1, 0, −0,1035, 0, 0) |
| J3 cotovelo | y | (−0,35, 0, 0,1035) | (0, 1, 0, −0,1035, 0, −0,35) |
| J4 punho 1 | y | (−0,132, 0, 0,1605) | (0, 1, 0, −0,1605, 0, −0,132) |
| J5 punho 2 | z | (−0,062, 0, 0,1605) | (0, 0, 1, 0, 0,062, 0) |
| J6 punho 3 | x | (−0,0128, 0, 0,1605) | (1, 0, 0, 0, 0,1605, 0) |

M = pose da ponta na configuração zero: sem rotação, posição (0,0382; 0; 0,1605) m. A
**ponta** é o centro da face do último elo (link06), 5,1 cm à frente da origem dele.

**Validação contra o simulador** (`testes/validar_fkine.py`): 18 configurações (home, cada
junta no mínimo e no máximo, 5 aleatórias). No MuJoCo, a pose da ponta é lida de um *site*
acrescentado ao `link06` por código (`simulacao/carregar.py`), sem alterar o `z1.xml`.

Resultado: erro máximo de **2,6 × 10⁻¹³ mm** em posição e **3,1 × 10⁻¹⁴ °** em orientação
(critério: < 1 mm e < 0,5°). Tabela completa em `figuras/parte_a_tabela.md`.

O erro é praticamente zero (arredondamento numérico) porque os parâmetros do PoE foram tirados
do mesmo arquivo que o simulador usa. A validação confirma que a derivação dos eixos, dos
pontos, de M e do sentido de rotação está certa. Ela **não** mede a diferença entre o modelo e
o robô real (folgas, tolerâncias de fabricação), que não temos como medir aqui.

## Parte B: cinemática inversa

**Método: numérico, mínimos quadrados amortecidos (DLS)** pela jacobiana geométrica
(`cinematica/ik.py`). O punho do Z1 não é esférico (os eixos J4 e J5 estão 7 cm afastados),
então não há o desacoplamento posição/orientação da solução fechada clássica.

A cada iteração: erro e = [p_d − p ; log(R_d Rᵀ)], passo Δq = Jᵀ(JJᵀ + λ²I)⁻¹e, e
q ← satura(q + Δq) nos limites das juntas. O λ cai quando o passo reduz o erro e sobe
quando aumenta (estilo Levenberg-Marquardt). Para quando |e_pos| < 1 µm e |e_ori| < 10⁻⁶ rad.

**Múltiplas soluções.** Sem limites, uma pose do Z1 tem até 8 soluções (arranjos de base,
cotovelo e punho, como nos braços UR, que também têm três juntas paralelas). Com os limites do
Z1 (J2 de 0 a 170°, J3 só negativo, J4 ±87°, J5 ±77°), nos testes sobraram no máximo 2: **base de frente
para o alvo** ou **base de costas, com o braço inclinado para trás**. `ikine_todas()` procura
a partir de várias configurações iniciais e guarda as soluções distintas; `escolher_solucao()`
descarta as que colidem com a cena (contatos no MuJoCo) e fica com a mais próxima da
configuração atual (menor movimento das juntas). Ver `figuras/parte_b_solucoes.png`.

**Falhas avisadas, nunca silenciosas:** `IKInalcancavel` (posição a mais de 0,755 m do ombro)
e `IKNaoConvergiu` (nenhuma solução dentro dos limites). Exemplos em `figuras/parte_b_casos.md`:
uma pose a 0,9 m, uma orientação impossível pelos limites e uma pose gerada com J5 = 100°.

**Teste de ida e volta** (`testes/teste_ida_volta_ik.py`):

Teste de ida e volta com N = 150 configurações sorteadas dentro dos limites.

| Modo | Sucesso | Erro máx. posição (mm) | Erro máx. orientação (°) | Iterações médias (da busca que convergiu) |
|---|---|---|---|---|
| uma busca (de home) | 65.3% | 8.38e-04 | 4.12e-05 | 17.1 |
| ikine (com sementes) | 100.0% | 8.93e-04 | 5.57e-05 | 21.0 |

Nos 150 sucessos da ikine, 135 devolveram a mesma configuração sorteada e 15 devolveram outra configuração que leva à mesma pose.

## Parte C: cinemática diferencial

**Jacobiana geométrica 6×6**, referencial da base (= mundo), linhas [v da ponta; ω]
(`cinematica/jacobiana.py`). Coluna i = [zᵢ × (p_ponta − oᵢ); zᵢ], com o eixo zᵢ e o ponto oᵢ
da junta i movidos pelas juntas anteriores (produto parcial do PoE).

Jacobiana geométrica 6x6, referencial da base, linhas [v da ponta; ω].

| Comparação | Maior diferença em 20 configurações |
|---|---|
| Diferenças finitas centrais da fkine (h = 1e-6 rad) | 2.31e-10 |
| mj_jacSite do MuJoCo (site da ponta) | 1.44e-15 |

Unidades: m/rad nas 3 primeiras linhas e rad/rad nas 3 últimas. A diferença para as diferenças finitas é o erro de truncamento e arredondamento da aproximação numérica.

**Singularidades.** O determinante fatora em três termos (calculado com o sympy e conferido
numericamente em 500 configurações):

det J = 7/2e7 · (57 cos q3 − 218 sen q3) · (57 sen(q2+q3) − 350 cos q2 + 218 cos(q2+q3) + 70 cos(q2+q3+q4)) · cos q5

(comprimentos do z1.xml em mm: 350 braço, 218 e 57 antebraço, 70 entre J4 e J5). Não depende
de q1 nem de q6.

| Família | Condição | Tipo | Alcançável? | Direção que some |
|---|---|---|---|---|
| Cotovelo esticado | q3 = −165,35° | fronteira (borda externa) | não, por 0,35° (limite: −165°) | radial: afastar a ponta do ombro |
| Cotovelo dobrado | q3 = +14,65° | fronteira (borda interna) | não (limite: 0°; colide em −1,4°) | radial: aproximar a ponta do ombro |
| Ombro | o centro do punho (onde os eixos de J5 e J6 se cruzam) fica sobre o eixo de J1 | interna | **sim** | lateral, perpendicular ao plano do braço |
| Punho | q5 = ±90° (eixos de J4 e J6 paralelos) | interna | não (limite: ±77°) | uma rotação da ferramenta |

A única singularidade exata dentro dos limites é a de **ombro**, mostrada no simulador em
`figuras/parte_c_singularidade.png`. Detalhes em `figuras/parte_c_singularidades.md`.

**Manipulabilidade.** Mapa de w variando q2 e q3 (`figuras/parte_c_mapa_w.png`), para a
jacobiana completa e para a parte linear, com as curvas singulares, os limites e a região de
colisão. Elipsoides de velocidade linear em `figuras/parte_c_elipsoides.png` (sobre o robô)
e `figuras/parte_c_elipsoides_3d.png` (mesma escala):

Elipsoide de velocidade linear: eixos = vetores singulares à esquerda de J_v, semi-eixos = valores singulares σ_i (m/s por rad/s de velocidade de junta).

| Configuração | q (graus) | σ de J_v (m/rad) | w_v | κ_v | σ_min de J (6x6) |
|---|---|---|---|---|---|
| bem condicionada | (0, 140, -100, 0, 30, 0) | (0.692, 0.601, 0.206) | 0.0856 | 3.4 | 0.1141 |
| intermediária | (0, 40, -110, -60, 30, 0) | (0.766, 0.360, 0.112) | 0.0309 | 6.8 | 0.1014 |
| quase singular (braço esticado) | (0, 80, -165, -15, 0, 0) | (0.861, 0.163, 0.001) | 0.0001 | 1278.6 | 0.0007 |

Leitura: quanto mais “redondo” o elipsoide, mais o robô consegue mover a ponta igualmente em qualquer direção. Perto da singularidade de cotovelo ele achata: com o braço esticado, a ponta quase não consegue se afastar do ombro.

## Parte D: controle de velocidade (base comum aos cenários)

**Juntas em modo velocidade.** O `z1.xml` do Menagerie tem atuadores de posição. Sem alterar o
arquivo, `simulacao/carregar.py` (função `carregar_modelo_velocidade`) troca cada atuador por
um atuador de **velocidade** do MuJoCo: torque = kv·(q̇_comando − q̇), com kv = 100 N·m·s/rad.
O `data.ctrl` passa a ser a velocidade desejada de cada junta (rad/s), limitada a ±180°/s
(folha de dados). O torque continua limitado a ±30 N·m (±60 no ombro), como no `z1.xml`.

**Compensação de gravidade.** Um atuador de velocidade puro deixaria o braço cair devagar.
Os corpos do robô têm `gravcomp = 1` e as juntas `actgravcomp`: o torque que segura o peso sai
dos próprios motores e conta no limite de torque, como num controlador real. Teste: parado por
3 s com comando zero, a deriva é de 10⁻¹⁹ graus.

**Laço resolved-rate** (`cenarios/controle_velocidade.py`), a cada passo de 2 ms:
q̇ = J#(q)·(ẋ_d + K·e), com e = [p_d − p; log(R_d Rᵀ)], K = 10 s⁻¹ (K·Δt = 0,02 < 2) e J# =
inversa, pseudoinversa ou DLS (λ fixo ou adaptativo por σ_min, como na aula).

**Limites reais e o que o controlador faz:**

| Limite | Valor | Ação |
|---|---|---|
| Velocidade de junta | ±180°/s | o vetor q̇ inteiro é escalonado pelo mesmo fator (a ponta segue na mesma direção, mais devagar) |
| Posição de junta | o mais restritivo entre modelo e folha de dados (J2 0–170°, J4 ±80°, J5 ±77°…) | a junta que sairia do limite (margem de 2°) tem a velocidade zerada |
| Aceleração do comando | 15 rad/s² | a variação do comando entre passos é limitada, como nos perfis dos acionamentos reais |

O limite de aceleração foi necessário: com um salto no comando, o torque pedido passa de
30 N·m, satura, e o atuador de velocidade com o integrador implícito do MuJoCo oscila nas
juntas do punho (que têm inércia muito pequena). Com a rampa, os motores seguem o comando com
97 a 99% da velocidade em regime (a diferença é o atrito e o amortecimento das juntas, que o
termo K·e corrige). Ver `figuras/etapa4_motores.png`.

**Tudo é medido no simulador:** q e q̇ das juntas, pose e velocidade do *site* da ponta
(`mj_objectVelocity`) e o torque de cada motor, gravados em CSV a cada passo.

**Figura de três painéis** (`cenarios/graficos.py`), com tempo compartilhado: (1) q e q̇ com os
limites tracejados; (2) posição desejada × medida, |v| desejada × medida e erro; (3) w e σ_min.
Linhas verticais marcam o mínimo de σ_min e os trechos em que algum limite atuou. Exemplo de
teste numa reta de 20 cm: `figuras/etapa4_demo_tres_paineis.png` (erro máximo 0,7 mm).

## Cenário 1: reta a velocidade controlada

A ponta leva o tubo em **linha reta** de cima do tubo-alvo até cima da vaga da centrífuga
(53 cm), com **perfil trapezoidal** (10 cm/s, 25 cm/s²) e a **ferramenta sempre para baixo**.
No Projeto 1 esse transporte era feito no espaço das juntas e a ponta fazia uma curva; aqui a
reta é imposta no espaço da tarefa. Figuras: `figuras/cenario1_tres_paineis.png` e, para a
variante no limite do punho, `figuras/cenario1_limite_tres_paineis.png`.

Reta de 0.534 m, v_max = 0.1 m/s, a_max = 0.25 m/s², ferramenta para baixo, DLS com λ adaptativo, K = 10 s⁻¹.

| Execução | Duração | Erro máx. | Erro médio (v constante) | Erro de velocidade (v constante) | Erro de orientação máx. | σ_min mínimo | max q̇ | max torque | Limite de posição atuou? |
|---|---|---|---|---|---|---|---|---|---|
| ponto final a 24 cm | 5.74 s | 0.80 mm | 0.72 mm | 1.14 mm/s | 0.106° | 0.125 | 23°/s | 8.7 N·m | não |
| variante: ponto final a 27 cm | 5.77 s | 2.07 mm | 0.73 mm | 1.17 mm/s | 0.721° | 0.114 | 23°/s | 8.7 N·m | sim (1 junta) |

Na variante, a pose final exige o punho 1 em 78.8°: dentro do limite real de 80° (o modelo deixaria ir até 87°), mas dentro da margem de segurança de 2°. O controlador zerou a velocidade dessa junta ao entrar na margem e a ponta parou 2.0 mm antes do fim da reta. Por isso o cenário principal termina 3 cm mais baixo.

## Cenário 2: passagem perto da singularidade

Ponto singular: q = (0.0, 40.0, -47.0, 40.0, 0.0, 0.0)°, ponta em [0.084 0.    0.319] m. A reta vai de [0.096 0.15  0.319] a [ 0.096 -0.15   0.319] m (lateral, a direção perdida), 12 mm à frente do ponto singular, a 0.04 m/s, com a orientação fixa.

| Execução | max q̇ pedido por J# | max q̇ medido | escalonamento mínimo | erro máx. | erro de orientação máx. | erro final | σ_min mínimo | junta parada no limite? |
|---|---|---|---|---|---|---|---|---|
| pseudoinversa | 211°/s | 178°/s | 0.85 | 0.7 mm | 0.2° | 0.0 mm | 0.0083 | não |
| DLS λ_max = 0.01 | 175°/s | 172°/s | 1.00 | 4.8 mm | 0.1° | 0.0 mm | 0.0076 | não |
| DLS λ_max = 0.03 | 626°/s | 97°/s | 1.00 | 136.5 mm | 62.6° | 136.5 mm | 0.0000 | sim |

**Por que λ_max = 0,01.** No DLS, o ganho na direção quase singular é σ/(σ² + λ²), que nunca passa de 1/(2λ). Com a ponta a 4 cm/s, a velocidade de junta pedida nessa direção fica limitada a cerca de 0,04/(2·0.01) = 2 rad/s (115°/s), mais a correção K·e: abaixo dos 180°/s do motor. Foi o menor λ que manteve o pedido abaixo do limite nesta velocidade (testado: λ_max = 0,005 pediu 192°/s e 0,007 pediu 183°/s). Longe da singularidade (σ_min > 0.03) λ = 0 e o DLS vira a pseudoinversa.

**O que os números mostram.** A pseudoinversa pede mais que o motor aguenta perto da singularidade; quem a salva é o escalonamento de velocidade, que desacelera a ponta inteira. O DLS com λ bem escolhido pede menos (sem passar do limite) e paga com um erro um pouco maior durante a passagem. Com λ exagerado, o amortecimento é tão forte que a base não gira o suficiente: o robô entra na singularidade (σ_min chega a 0), onde o DLS tem ganho quase zero justamente na direção que precisava corrigir. O punho 1 vai parar na margem do limite de 80° e a ponta não consegue mais seguir a reta: o erro cresce até o fim.

Figuras: `figuras/cenario2_pinv_tres_paineis.png`, `figuras/cenario2_dls_tres_paineis.png` e a
comparação das três execuções no mesmo gráfico, `figuras/cenario2_comparacao.png`.

## Cenário 3: seguir um tubo na esteira

Em laboratórios automatizados os tubos chegam por esteiras. Para pegar um tubo sem parar a
esteira, a garra precisa acompanhá-lo por cima, na mesma velocidade. A cena ganha (por código,
em `simulacao/carregar.py`) uma esteira 46 cm à frente da base e um tubo que anda sobre ela
(corpo *mocap* movido a cada passo). O robô espera o tubo na entrada da janela alcançável,
acompanha até a saída e para. Figuras: `figuras/cenario3_cena.png`,
`figuras/cenario3_tres_paineis.png`, `figuras/cenario3_sem_ff_tres_paineis.png` e
`figuras/cenario3_comparacao.png`.

Esteira em x = 0.46 m, tubo a 6 cm/s no sentido −y, ponta 3 cm acima da tampa (z = 0.166 m), ferramenta para baixo, DLS adaptativo, K = 10 s⁻¹.

**Janela alcançável** (IK dentro dos limites, com 2,5° de folga):

- com os limites reais da folha de dados: y de -0.17 a +0.17 m (**34 cm**, 5.7 s de acompanhamento);
- com os limites do modelo do Menagerie: y de -0.22 a +0.22 m (44 cm).

O que limita é o punho 1: com a ferramenta para baixo e longe da base, J4 precisa passar de 77,5° (80° do limite real menos a folga). O limite real tira 10 cm da janela em relação ao modelo.

| Execução | erro médio acompanhando | erro máximo acompanhando | σ_min mínimo | max q̇ |
|---|---|---|---|---|
| com alimentação direta (x_ponto_d) | 0.73 mm | 0.76 mm | 0.074 | 12°/s |
| sem alimentação direta (só K·e) | 6.68 mm | 6.71 mm | 0.074 | 11°/s |

Sem a alimentação direta, o erro em regime é cerca de v/K = 0.06/10 = 6 mm: a ponta só anda quando já está atrasada. Com x_ponto_d na lei de controle, ela anda junto com o tubo e o erro cai para a fração de milímetro que sobra do atrito das juntas. É isso que torna o controle de velocidade necessário aqui: o alvo não para.
