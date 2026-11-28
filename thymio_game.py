# 实体控制入口：校准前禁止自动运动
import pygame
from tdmclient import ClientAsync
from robot import Robot
from camara import Camera
from fog_map import FogMap
from exploration import Exploration
from puzzle import Puzzle
from ui import GameUI
from time import monotonic

async def main():
    with ClientAsync() as client:
        node=await client.wait_for_node()
        start=monotonic()
        while node.status != client.NODE_STATUS_AVAILABLE:
            if monotonic()-start>10: raise RuntimeError('Thymio indisponível')
            await client.sleep(.1)
        await node.lock()
        robot=Robot(node); camera=ui=None
        try:
            await robot.stop()
            await robot.init_sensors()
            camera=Camera(); ui=GameUI(); fog=FogMap(); exploration=Exploration(fog); puzzle=Puzzle()
            print('Modo de diagnóstico: motores parados. Calibração necessária.')
            last=None; last_scan=0
            while ui.handle_events():
                frame=camera.read()
                if frame is None: break
                if monotonic()-last_scan>.3:
                    qr=camera.scan_qr(frame); last_scan=monotonic()
                    if qr and qr!=last:
                        if qr.startswith('BOX_'): puzzle.scan(qr)
                        else: print(f'Código reconhecido: {qr}; posição não confirmada.')
                    last=qr
                ui.render(frame,fog,state='Diagnóstico',has_key=False,exploration=exploration)
                await client.sleep(.05)
        finally:
            try: await robot.stop()
            finally:
                try: await node.unlock()
                finally:
                    if camera: camera.close()
                    if ui: ui.close()
if __name__=='__main__': ClientAsync.aw(main())
