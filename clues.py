import json
from maze import QR_POSITIONS
# 线索只影响探索优先级，不允许绕过安全检查
CLUES = {
 'QR4': ('EAST','Procura uma passagem a leste.'),
 'QR5': ('SOUTH','Procura a ligação pelo corredor inferior.'),
 'QR6': ('SOUTH','Regressa ao cruzamento.'),
 'QR7': ('EAST','Procura uma passagem a leste.'),
 'QR8': ('NORTH','Explora para norte.'),
 'QR9': ('WEST','Procura uma passagem a oeste.'),
 'QR10': ('NORTH','A saída necessita de uma chave.'),
 'QR11': ('EAST','Procura a caixa verde.'),
 'QR12': ('NORTH','A caixa encontra-se na zona superior.'),
 'QR14': ('','Empurra a caixa pelo lado esquerdo.'),
 'QR16': ('','Contorna a caixa antes de a empurrar.'),
 'QR17': ('','Procura BOX_left perto deste código.'),
}
CLUES = {q: {"type": "DIRECTION_HINT" if d else "PUZZLE_HINT", "direction": d, "message": m} for q,(d,m) in CLUES.items()}
for q,a in {"QR14":"PUSH_FROM_LEFT","QR16":"BYPASS_BOX","QR17":"SEEK_BOX_LEFT"}.items(): CLUES[q]["action"]=a
def encode(qr):
    if qr not in CLUES: return qr
    direction,message=CLUES[qr]["direction"],CLUES[qr]["message"]
    return json.dumps({'id':qr,'direction':direction,'message':message},ensure_ascii=False)
def decode(data):
    try:
        obj=json.loads(data)
        if isinstance(obj,dict): data=obj.get('id','')
    except (ValueError,TypeError): pass
    return data if isinstance(data,str) and (data in QR_POSITIONS or data in ('BOX_left','BOX_right')) else None
def hint_bonus(clues, frontier, start):
    if not clues:return 0
    clue=list(clues.values())[-1]
    direction=clue.get("direction") if isinstance(clue,dict) else clue[0]
    dx,dy=frontier[0]-start[0],frontier[1]-start[1]
    return 3 if {'NORTH':dy<0,'SOUTH':dy>0,'EAST':dx>0,'WEST':dx<0}.get(direction,False) else 0
