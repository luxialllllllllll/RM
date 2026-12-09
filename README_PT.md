# Escape Room Robótico — Thymio

Projeto em Python para um robô Thymio que explora um labirinto físico, lê pistas em códigos QR, desloca uma caixa e procura a saída após obter uma chave virtual.

A aplicação combina navegação numa grelha, planeamento A*, exploração por fronteiras, sensores de proximidade e referências visuais. A interface apresenta a câmara, o conhecimento do mapa, os percursos e o estado da missão.

## Requisitos e instalação

- Computador com Python e acesso a uma câmara. A implementação da câmara tenta inicialmente o backend DirectShow do Windows.
- Thymio ligado ao computador e disponível através do Thymio Device Manager (TDM).
- Labirinto e códigos QR colocados de acordo com `maze.py`.

Na pasta do projeto, instalar as dependências utilizadas pelo código:

```powershell
python -m pip install tdmclient opencv-python numpy pygame-ce "qrcode[pil]"
```

`pygame-ce` fornece o módulo `pygame`. Não existe atualmente um ficheiro de dependências com versões fixadas; a instalação acima não constitui uma configuração de versões certificada.

Em `camara.py`, verificar `CAMERA_ID` se houver mais de uma câmara. A resolução solicitada é 1280 × 720, com 30 imagens por segundo; os valores efetivos dependem do dispositivo.

## Executar com o robô

1. Ligar o Thymio e disponibilizá-lo no TDM. Fechar outras aplicações que estejam a controlar os motores.
2. Ligar a câmara e colocar o robô na posição e orientação iniciais definidas em `maze.py`.
3. Executar na pasta do projeto:

```powershell
python -X utf8 thymio_game.py
```

Este comando controla o robô físico e pode iniciar movimentos. A aplicação aguarda um Thymio disponível e bloqueia o acesso ao dispositivo durante a sessão.

Na janela da aplicação:

| Tecla | Função |
| --- | --- |
| Espaço | Pausar ou continuar |
| Esc | Terminar |

O encerramento procura parar os motores, fechar a câmara e a interface e libertar o robô.

## Organização do projeto

| Ficheiro | Responsabilidade |
| --- | --- |
| `thymio_game.py` | Coordenação da missão e transições entre exploração, mecanismo e saída |
| `robot.py` | Motores, velocidades, temporização e proteção por sensores |
| `navigation.py` | Execução dos percursos e gestão da posição e orientação |
| `camara.py` | Aquisição de imagens e deteção e confirmação de QR |
| `maze.py` | Grelha, posições dos QR, posições de paragem e orientações |
| `regions.py` | Regiões que podem ser reveladas durante o jogo |
| `fog_map.py` | Mapa conhecido, obstáculos, chave e histórico de movimento |
| `exploration.py` | Seleção de objetivos e fronteiras de exploração |
| `path_planner.py` | A* com custos de deslocamento e mudança de orientação |
| `clues.py` | Interpretação dos identificadores e conteúdo das pistas |
| `puzzle.py` | Estados do mecanismo, alinhamento e validação do empurrão |
| `ui.py` | Desenho da interface |
| `ui_process.py` | Processo de apresentação separado do controlo |

## Funcionamento da missão

### Exploração e localização

Antes da primeira confirmação de QR4, o fluxo inicial mantém a procura dessa referência. Na transição de QR4 para QR5, uma paragem sem confirmação de QR5 não deve provocar uma procura automática de outra direção: o robô repete a leitura e permanece parado se não conseguir confirmá-la.

QR5, QR7 e QR8 fazem parte do percurso de aproximação à zona do mecanismo. Depois de confirmar QR8, a aplicação utiliza um fluxo específico de procura de QR13 para evitar uma mudança prematura de direção baseada apenas na posição estimada.

O mapa estrutural é predefinido; este projeto não implementa SLAM. A apresentação revela progressivamente informação, mantendo ocultas as zonas desconhecidas. O caminho planeado, o histórico confirmado e o movimento estimado são conceitos distintos.

Uma leitura QR associa o robô a uma posição de paragem e orientação conhecidas. Entre referências, o movimento é estimado por tempo e comandos. A leitura não mede continuamente a posição em centímetros nem o ângulo físico do chassis.

### Mecanismo e caixa

A sequência de referências do mecanismo é:

```text
QR13 → BOX_right → QR16 → QR14 → QR17 → BOX_left
```

Após QR17, o robô roda para encontrar `BOX_left`, corrige o enquadramento do QR, aproxima-se em pequenos movimentos e verifica as condições para empurrar.

O alinhamento final utiliza duas imagens novas dentro da tolerância configurada em `puzzle.py`. As correções angulares são temporizadas. Centrar o código na imagem não equivale a medir a perpendicularidade do chassis à caixa.

O contacto frontal esperado com a caixa é tratado de forma específica nestas ações. As proteções exteriores e traseiras permanecem ativas. Não existe medição de força de contacto.

O empurrão está configurado para 9 segundos com `PUSH_SPEED = 60`. O objetivo aproximado de 15 cm exige calibração física: o programa não mede diretamente a distância percorrida pela caixa.

### Chave e saída

Na configuração atual, `SIMULATE_MECHANISM = True` atribui a chave virtual após a conclusão válida do empurrão. Não se trata de um sinal recebido de um sensor físico do mecanismo.

Depois do empurrão, o robô executa o afastamento previsto e roda à direita para procurar QR19. Esta rotação não acrescenta os recuos de preparação da navegação normal, mas mantém a proteção contra obstáculos antes e durante o movimento.

```text
Empurrão concluído → chave virtual → afastamento → QR19 → QR15 → saída
```

QR19 está uma célula à esquerda de QR16, na parede inferior da zona da caixa, e é lido com orientação sul. QR19 fornece a indicação para encontrar QR15; não atribui a chave. QR15 valida a autorização de saída. A configuração atual também utiliza `SIMULATE_EXIT = True` para a confirmação final por software.

Estas opções de simulação não tornam os movimentos simulados: `thymio_game.py` continua a controlar o robô real.

## Calibração e parâmetros

Os valores de referência devem ser consultados diretamente nos ficheiros, pois são ajustados durante os ensaios.

| Local | Parâmetros principais |
| --- | --- |
| `robot.py` | `SPEED`, `SLOW_SPEED`, `TURN_SPEED`, `PUSH_SPEED` |
| `robot.py` | `TURN_90_TIME` e calibrações locais `QR4_TURN_90_TIME`, `QR5_TURN_90_TIME`, `QR7_TURN_90_TIME`, `QR8_TURN_90_TIME` |
| `robot.py` | `OBSTACLE_THRESHOLD`, `QR5_STOP_THRESHOLD`, `QR7_STOP_THRESHOLD` e limiares de rotação |
| `robot.py` | `CELL_MOVE_TIME`, `CONTROL_INTERVAL`, `PUSH_TIME` |
| `puzzle.py` | `ALIGN_TOLERANCE`, `ALIGN_ANGLE`, `ALIGN_CONFIRMATIONS` |
| `thymio_game.py` | `AFTER_PUSH_RETREAT_TIME` e opções de confirmação por software |

As calibrações locais de rotação aplicam-se apenas às transições previstas: QR4 à direita para QR5, QR5 à direita para QR7, QR7 à esquerda para QR8 e QR8 à esquerda para o corredor de QR13.

QR5 e QR7 estão configurados para rodar sem recuo automático. As constantes antigas de recuo de QR5 ainda presentes em `robot.py` não significam que esse recuo esteja ativo no fluxo atual de navegação.

Durante a rotação específica à direita em QR5, o sensor esquerdo frontal utiliza o limite `QR5_LEFT_FRONT_SWEEP_THRESHOLD = 5000`. Os restantes sensores mantêm os critérios próprios de proteção. A verificação anterior ao movimento continua ativa.

Os limiares são leituras de proximidade, não distâncias em centímetros. Aumentar um limiar permite maior aproximação e não comprova que existe espaço para rodar. Os tempos também não garantem ângulos exatos: piso, carga e bateria influenciam o resultado. Alterar um parâmetro de cada vez e reiniciar a aplicação para carregar os novos valores.

## Interface e atualização do mapa

A interface corre num processo separado. Os instantâneos são enviados com um intervalo mínimo configurado de 0,1 segundos, sem acumular uma longa fila de imagens antigas. O controlo dos motores não aguarda cada desenho da interface.

O intervalo nominal de controlo é de 0,05 segundos, mas não representa uma garantia de tempo real estrito. A comunicação e o sistema operativo podem introduzir atrasos.

Uma posição estimada ou uma rotação interrompida não deve ser interpretada como localização confirmada. O histórico estimado pode permanecer visível sem ser convertido artificialmente em percurso confirmado.

## Códigos QR e impressão

Os códigos atuais contêm identificadores curtos. As pistas correspondentes ficam no programa, reduzindo a densidade da imagem impressa.

Para regenerar os PNG:

```powershell
python -X utf8 generate_qr.py
```

O gerador escreve as imagens em `qrcodes/`; não atualiza automaticamente os PDF de impressão.

- `output/pdf/qr_codes_3x3cm.pdf`: folha existente com códigos de 3 × 3 cm, incluindo margem branca.
- `output/pdf/qr_codes_5x5cm.pdf`: versão existente de 5 × 5 cm.
- `qrcodes/print_QR19_3x3cm.html`: página suplementar para imprimir QR19 com 3 × 3 cm.

Imprimir em A4 a 100% ou tamanho real, sem ajustar à página. Os PDF existentes não incluem o novo QR19; utilizar a página suplementar. Os códigos antigos cujo identificador não mudou podem ser reutilizados nas novas posições. Os outros PDF e documentos Word em `qrcodes/` incluem material histórico.

## Verificação sem hardware

Executar os testes a partir da pasta do projeto:

```powershell
python -B -X utf8 test_navigation_flow.py
python -B -X utf8 test_motion_control.py
python -B -X utf8 test_ui_process.py
```

Estes testes verificam regras de navegação, controlo e interface com componentes simulados. Não substituem ensaios de distância, ângulo ou contacto com o robô físico.

Ferramentas adicionais:

- `test_simulation.py`: ferramenta de simulação; não valida a calibração física.
- `teste_map.py`: visualização do mapa de projeto completo, sem ligação ao robô. Não corresponde à revelação progressiva da missão.
- `calibration.py`: calibração com hardware; pode mover os motores.
- `keyboard_control.py`: condução manual com hardware; pode mover os motores.

## Diagnóstico

### Comunicação e registo das rodas

Cada execução cria um CSV em `motion_diagnostics/`. Inclui o alvo confirmado
dos dois motores, as velocidades reportadas por `motor.left.speed` e
`motor.right.speed`, a idade de cada leitura e erros de comunicação.
Valores vazios indicam ausência de dados; valores antigos não são medições atuais.
Na simulação, as velocidades são ideais e não representam ensaios físicos.
O ficheiro é escrito numa thread separada, sem bloquear o controlo dos motores.

Um comando recusado ou sem resposta em 1 segundo bloqueia novos movimentos.
A paragem tenta enviar zero até três vezes, sem assumir sucesso antes da resposta.
O TDM envia alterações de variáveis: um campo ausente conserva o último valor.
Mais de 2 segundos sem qualquer mensagem de variáveis invalida a comunicação;
a ausência isolada de `prox.horizontal` não significa perda de ligação.
Os campos `*_age_s` indicam a idade da última atualização daquele valor;
`stream_age_s` indica a idade da última mensagem do fluxo. Não se trata de
um contador de amostras físicas: esta proteção não deteta um sensor individual
congelado enquanto outras variáveis continuam a chegar. A aplicação
fica bloqueada após uma falha: verificar a ligação e reiniciar a sessão.

Ao sair normalmente, a aplicação envia zero e exige atividade do fluxo após
o comando, com os últimos valores reportados das duas rodas próximos de zero.
Valores iguais não precisam de ser retransmitidos. Se não conseguir confirmar,
mostra um erro explícito.
Isto não é um watchdog instalado no robô: encerramento forçado do processo,
perda total de ligação ou alimentação do computador podem impedir a paragem.
Se o robô continuar em movimento, desligá-lo pelo botão físico.

Teste de falhas, sem hardware: `python -B -X utf8 -m unittest test_motion_io`.

| Sintoma | Informação a verificar |
| --- | --- |
| O robô não é encontrado | Ligação ao TDM e disponibilidade do dispositivo |
| Não aparece imagem | `CAMERA_ID` e utilização da câmara por outra aplicação |
| QR não confirmado | Identificador esperado, focagem, reflexos, margem branca e imagem completa do código |
| Paragem pouco depois de rodar | Leituras após a rotação e `Diagnóstico da paragem`; um sensor frontal oblíquo pode observar uma parede lateral |
| Rotação interrompida | Sensor e limiar indicados no registo; distinguir interrupção anterior ao movimento de interrupção durante a rotação |
| Percurso aparece estimado | Ausência de nova referência QR ou movimento que invalidou a localização |
| Saída não encontrada após o empurrão | Leitura efetiva de QR19, alinhamento com essa parede e correspondência entre montagem física e mapa |

Os ficheiros em `qr_diagnostics/` guardam evidências úteis para analisar leituras. `__pycache__/` contém apenas a cache de Python. Conservar registos dos ensaios problemáticos antes de limpar ficheiros de diagnóstico.

## Limitações

O projeto utiliza movimento temporizado e referências QR discretas, sem garantia de distância ou ângulo físico exatos. Os sensores de proximidade não identificam por si só se um objeto é uma parede ou a caixa. O mapa digital deve corresponder à montagem real, incluindo espaço para o chassis, a câmara e os acessórios. A confirmação atual da chave e da saída é feita por software.
