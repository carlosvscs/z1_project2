# Cenário 3: seguir o tubo na esteira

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
