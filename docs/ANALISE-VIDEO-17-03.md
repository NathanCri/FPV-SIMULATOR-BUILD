# Análise do vídeo 2026-12-21_17-03-16 (jogo de referência + Keyviz)

Como foi medido: o vídeo (239 s, 30 fps) foi reduzido a 15 fps. As teclas vêm das tampas brancas do Keyviz (a tecla Alt foi ignorada). O movimento da câmera vem de fluxo óptico (pontos do cenário, sem a mira e sem o OSD): rotação da imagem = taxa de rolagem (roll) em graus/s; deslocamento vertical/horizontal da imagem = pitch/yaw em pixels/s (a abertura da câmera (FOV) não é conhecida, então esses dois ficam em pixels).

## Uso das teclas (239 s)
| tecla | tempo apertada | toques | duração mediana | p90 |
|---|---|---|---|---|
| W | 133,8 s | 20 | 5,3 s | 11,6 s |
| S | 12,3 s | 4 | 2,6 s | 6,4 s |
| A | 17,6 s | 11 | 0,67 s | 5,3 s |
| D | 25,2 s | 18 | 0,57 s | 3,4 s |
| seta cima / baixo | 58 s / 57 s | 35 / 35 | 1,3 s / 0,9 s | 3,5 s / 3,7 s |
| seta esq. / dir. | 64 s / 56 s | 35 / 36 | 1,0 s / 1,0 s | 4,9 s / 3,6 s |
| Space | 9,3 s | 3 | só para armar | |

W fica apertado mais da metade do tempo (é o acelerador, o jogador voa com ele quase sempre ligado). As setas e A/D são toques curtos de cerca de 1 s ou menos.

## Resposta do drone (correlação tecla x movimento, sem atraso perceptível)
- Seta direita: roll negativo na imagem (correlação -0,36); seta cima: imagem desce/sobe (-0,38 em dy); D: imagem se desloca para a esquerda (-0,36 em dx). Os sinais batem com as nossas teclas (D = virar à direita).
- Atraso entre apertar e girar: menos de 1 quadro a 15 fps (< 70 ms). A taxa chega ao pico em cerca de 2 quadros (0,13 s).
- Ao soltar uma seta a rotação para e volta em sentido contrário por cerca de 0,2 s (roll mediano -68 graus/s, 33 toques e 46 soltadas limpas): o drone volta ao nível sozinho.
- Rotação acumulada por um toque de roll: 11 graus (0,4 a 0,8 s), 15 graus (0,8 a 1,5 s), 37 graus (1,5 a 3 s). Pico de roll por toque: mediana 87 graus/s, p75 100 graus/s.
- Taxa mantida com a seta segurada por mais de 0,6 s: mediana perto de zero (p90 de 61 graus/s no roll). Ou seja: segurar a seta NÃO gira o drone sem parar.
- Yaw (A/D): pico por toque de cerca de 250 px/s e acumulado maior com a tecla segurada (218 px em mais de 3 s).

## Limites desta análise
- Poucos toques "limpos" (só uma tecla de cada eixo, sem outras): 33 de roll, 33 de pitch, 11 de yaw.
- Pitch e yaw estão em pixels, não em graus (FOV desconhecido). Uma estimativa com FOV de 100 a 120 graus dá 12 a 15 graus por toque de pitch.
- A leitura dos números do OSD (altitude e velocidade) por OCR não funcionou (texto borrado pela compressão). Só li à mão alguns quadros: por exemplo 13 m e 85 km/h, 26 m e 51 km/h, e 6 m e 73 km/h aos 16 s de voo.
- O peso e o modelo físico exato do drone de referência NÃO dá para medir só com este vídeo.

## O que foi aplicado
- Novo estilo de teclas `reference` (tecla T), ver CONVENTIONS-key-feel-section.md. O estilo atual continua o padrão.
- Não foi mudado: física do drone, modos, mouse, W/S.

---

# Vídeo 2026-12-21_17-48-42 (74 s de um voo só, foco no W)

Altitude (M) e velocidade (K, km/h) lidas do OSD a olho, uma por segundo (ver `LEITURA-OSD-17-48-42.csv`). Teclas pelo Keyviz a 15 fps. As letras das setas se confundem às vezes na classificação automática (cima/baixo, esquerda/direita), mas o W é confiável.

## O que o W faz
- W fica apertado em 66 s dos 74 s: é o acelerador mantido o voo todo. Soltar o W (aos 58 s) deixou a altura parada (14 m, 15 m, 14 m): sem W o drone paira.
- Da decolagem (W apertado a partir de 7 s) a subida vai a 1,5, 4,5, 7, 8, 8,5 m/s em segundos seguidos e **fica em cerca de 8 m/s** (7,5 a 8,5 m/s durante 8 s). Ela não continua acelerando: o empuxo máximo do W é modesto (cerca de 2 vezes o peso, a mesma subida que o arrasto vertical do nosso drone segura em 8 m/s).
- Constante de tempo da subida: cerca de 1 s.
- Nosso W em acro dava 32 m/s de subida e passava de 2 g, ou seja, muito mais forte que o do jogo.

## Outras medidas
- Velocidade máxima vista: 113 km/h (31 m/s), em mergulho com W apertado e seta para frente.
- Altitude máxima neste voo: 119 m. Velocidade de subida máxima: 13 m/s (arremesso depois de mergulho); mergulho de até 20 m/s.
- Bateria (OSD): 12 mAh no início e 1101 mAh aos 57 s: cerca de 19 mAh/s (uns 69 A) com W apertado o tempo todo. Tensão: 22,8 V no início e 20,9 V aos 57 s. (A bateria do nosso jogo segue desligada.)
- LQ (qualidade do sinal): 100 perto, 75 aos 25 s, 41 aos 35 s, 33 aos 47 s (cai com a distância da base).

## O que foi aplicado
- No estilo `reference` (tecla T): o W dá no máximo 2 vezes o peso de empuxo (`topThrustRatio: 2`). Resultado nos testes: 4,7 m/s em 1 s, 6,5 m/s em 2 s e 7,9 m/s estável. Soltar o W volta a pairar.
- O estilo `current` não mudou (empuxo total dos motores).
