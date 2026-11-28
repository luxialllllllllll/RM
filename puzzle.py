# 独立谜题状态机；推动结果必须得到外部确认
class Puzzle:
    def __init__(self): self.state='IDLE'; self.has_key=False
    def scan(self,qr):
        if qr=='BOX_right' and self.state=='IDLE': self.state='SEEK_LEFT'
        elif qr=='BOX_left' and self.state=='SEEK_LEFT': self.state='ALIGN'
        elif qr=='QR13' and self.state=='FIND_KEY': self.state='DONE'; self.has_key=True
        return self.state
    def aligned(self):
        if self.state!='ALIGN': raise ValueError('Caixa não alinhada')
        self.state='PUSH'
    def verify(self,success):
        if self.state!='PUSH': raise ValueError('Puzzle inválido')
        self.state='FIND_KEY' if success else 'ERROR'
