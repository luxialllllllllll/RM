# 地图坐标方向：上方为北
DIRECTIONS=((0,-1),(1,0),(0,1),(-1,0))
class Navigation:
    def __init__(self,heading=0): self.heading=heading
    def commands(self,current,target):
        delta=(target[0]-current[0],target[1]-current[1])
        if delta not in DIRECTIONS: raise ValueError('Passo inválido')
        desired=DIRECTIONS.index(delta)
        turn=(desired-self.heading)%4
        return {0:[],1:['RIGHT'],2:['RIGHT','RIGHT'],3:['LEFT']}[turn]+['FORWARD']
    def confirm_turn(self,command):
        self.heading=(self.heading+(1 if command=='RIGHT' else -1))%4
