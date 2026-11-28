import qrcode
from pathlib import Path
from maze import QR_POSITIONS
from clues import encode
out=Path(__file__).parent/'qrcodes'
out.mkdir(exist_ok=True)
for qr in [*QR_POSITIONS,'BOX_left','BOX_right']:
    qrcode.make(encode(qr)).save(out/f'{qr}.png')
    print(f'{qr} criado com sucesso.')
