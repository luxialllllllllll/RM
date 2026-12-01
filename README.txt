RM — atualização: saída bloqueada e puzzle simulado

python test_core.py
python test_simulation.py --headless
python test_simulation.py

A saída (x=27..29, y=0..1) fica bloqueada até obter a chave.
O jogo termina apenas após QR15 autorizado e chegada a EXIT (28,0).
A caixa simulada desloca-se uma célula para leste, de (18,2) para (19,2), com avanço simultâneo do robô.
Esta é uma simulação discreta, não uma simulação de forças ou dimensões reais.
Os parâmetros físicos continuam por calibrar; não alterar os indicadores de segurança sem validação real.
