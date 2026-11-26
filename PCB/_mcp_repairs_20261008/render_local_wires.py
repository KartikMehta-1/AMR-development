"""Render readable close views from the current native PDF export."""
from pathlib import Path
import subprocess
out=Path(__file__).resolve().parent
exe='C:/Users/Kartik/.cache/codex-runtimes/codex-primary-runtime/dependencies/native/poppler/Library/bin/pdftoppm.exe'
for name,page,box in [
    ('local-wires-final-q13',8,(325,125,425,185)),
    ('local-wires-final-reference',8,(20,185,240,270)),
    ('local-wires-final-healthy',8,(170,205,330,291)),
    ('local-wires-final-opto',8,(275,195,445,281)),
    ('local-wires-final-usb',7,(162,46,295,160)),
]:
    x1,y1,x2,y2=box
    args=[exe,'-f',str(page),'-l',str(page),'-r','200','-x',str(round(x1*200/25.4)),'-y',str(round(y1*200/25.4)),'-W',str(round((x2-x1)*200/25.4)),'-H',str(round((y2-y1)*200/25.4)),'-singlefile','-png',str(out/'local-wires-final.pdf'),str(out/name)]
    subprocess.run(args,check=True)
    print(name+'.png')
