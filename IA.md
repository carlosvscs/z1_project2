# Diário de uso de IA


## Ferramentas

| Ferramenta | Onde | Para quê |
|---|---|---|
| Claude (Anthropic) | chat do claude.ai | planejar o projeto em 7 etapas a partir do projeto da AB1, padronizar os gráficos |
| Claude Code (Anthropic) | terminal, no meu computador | ajustar o vídeo e fazer correções no projeto|

Não usei servidor MCP.

## Como usei

Pedi o projeto por etapas, que a IA implementou praticamente sozinha, mas tomei as decisões do projeto, como cenários e a estrutura. Em cada etapa a IA entregava o código, os testes e as figuras, e eu conferia se existia algum erro e tentava entender o que ela fez.

---

## Episódio 1: descrição errada da singularidade de ombro

| Campo | Registro |
|---|---|
| Ferramenta / modelo | Claude (claude.ai) |
| Objetivo | encontrar e classificar as singularidades do Z1 |
| Pedido (resumo) | continuar para a etapa 3 do plano: jacobiana, singularidades e manipulabilidade |
| O que veio | det J fatorado em três termos (cotovelo, ombro e punho) |
| Estava correto? | em partes, pois a fórmula do det J estava certa, só que a interpretação física errada |
| Como verifiquei | contraexemplo no simulador na pose "acima do tubo" do cenário 1, o eixo de J5 cruza o eixo de J1 (distância 0,000 mm) e mesmo assim σ_min = 0,13, ou seja, não é singular. |
| Intervenção | notei o erro e pedi para que a IA se corrigisse (2 etapas depois) |
| Evidência | `figuras/ia/episodio1_a_erro.png`, `figuras/ia/episodio1_b_contraexemplo.png`, `figuras/ia/episodio1_c_correcao.png` |

## Episódio 2: motores em modo velocidade oscilando

| Campo | Registro |
|---|---|
| Ferramenta / modelo | Claude (claude.ai) |
| Objetivo | comandar as juntas em modo velocidade no MuJoCo |
| Pedido (resumo) | continuar para a etapa 4 do plano: atuadores de velocidade, compensação de gravidade e laço resolved-rate |
| O que veio | atuadores de velocidade trocados por código e o laço mandando o comando direto para os motores, sem limite de aceleração |
| Estava correto? | em partes, num degrau de velocidade, as juntas J3 a J6 oscilaram e chegaram a só 7% a 16% da velocidade comandada |
| Como verifiquei | teste de degrau, sem limite, medido/comandado = J3 0,07, J4 0,07, J5 0,13, J6 0,16, com o torque batendo no limite de ±30 N·m; com o limite de 15 rad/s², todas ficam entre 0,97 e 0,99 |
| Intervenção | pedi para a IA se corrigir, eu reproduzi o comportamento antes e depois desligando o limite e confirmei a correção |
| Evidência | `figuras/ia/episodio2_a_codigo.png`, `figuras/ia/episodio2_b_sem_limite.png`, `figuras/ia/episodio2_c_com_limite.png` |

## Episódio 3: ajuste do vídeo

| Campo | Registro |
|---|---|
| Ferramenta / modelo | Claude Code (terminal) |
| Objetivo | ajustar o vídeo para que se encaixe no tempo requisitado |
| Pedido (resumo) | ler o md do projeto e montar o vídeo baseado no que foi pedido |
| O que veio | o vídeo de 4:50 |
| Estava correto? | não ficou muito bom |
| Como verifiquei | assistindo ao vídeo, notei que faltavam partes importantes |
| Intervenção | pedi para que fosse reformatado para ficar da maneira adequada para a entrega |
| Evidência | o vídeo no drive |

---

## O que a IA não conseguiu fazer sozinha

- Os testes manuais no MuJoCo
- Notar as correções necessárias na etapa 3 e 5 da implementação
- A escolha do cenário novo
