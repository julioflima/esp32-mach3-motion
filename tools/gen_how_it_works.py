"""Draws docs/how-it-works.svg for the version in VERSION (or the version given).
Usage: python3 tools/gen_how_it_works.py [version]"""
import sys, os
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
VER = sys.argv[1] if len(sys.argv) > 1 else open(os.path.join(ROOT, "VERSION")).read().strip()
W,H=820,1300
o=[]
A=o.append
def esc(s): return s.replace("&","&amp;").replace("<","&lt;").replace(">","&gt;")
def text(x,y,s,size=15,fill="#e5e7eb",weight="normal",anchor="start",family="Helvetica, Arial, sans-serif"):
    A(f'<text x="{x}" y="{y}" font-family="{family}" font-size="{size}" font-weight="{weight}" fill="{fill}" text-anchor="{anchor}">{esc(s)}</text>')
def zone(y,h,label,col):
    A(f'<rect x="20" y="{y}" width="780" height="{h}" rx="18" fill="{col}" fill-opacity="0.12" stroke="{col}" stroke-width="2"/>')
    A(f'<rect x="40" y="{y-14}" width="{len(label)*9+28}" height="28" rx="14" fill="{col}"/>')
    text(54,y+5,label,14,"#ffffff","bold")
def step(n,y,h,title,lines,col,x=60,w=560):
    A(f'<rect x="{x}" y="{y}" width="{w}" height="{h}" rx="12" fill="#111827" stroke="{col}" stroke-width="2.5"/>')
    A(f'<circle cx="{x}" cy="{y+28}" r="20" fill="{col}" stroke="#0d1117" stroke-width="3"/>')
    text(x,y+34,n,18,"#ffffff","bold","middle")
    text(x+34,y+34,title,18,"#ffffff","bold")
    for i,l in enumerate(lines):
        text(x+34,y+62+i*22,l,15,"#cbd5e1")
def down(x,y1,y2,col="#f59e0b"):
    A(f'<line x1="{x}" y1="{y1}" x2="{x}" y2="{y2-10}" stroke="{col}" stroke-width="4"/>')
    A(f'<polygon points="{x-9},{y2-12} {x+9},{y2-12} {x},{y2+2}" fill="{col}"/>')

A(f'<svg xmlns="http://www.w3.org/2000/svg" width="{W}" height="{H}" viewBox="0 0 {W} {H}">')
A(f'<rect width="{W}" height="{H}" rx="20" fill="#0d1117"/>')
text(W/2,44,"How a move travels from G-code to the motor",24,"#ffffff","bold","middle")
text(W/2,70,"ESP32 Motion v"+VER+" - follow the numbers 1 to 6",15,"#94a3b8","normal","middle")

BL,PU,TE,AM,GR,RD="#3b82f6","#8b5cf6","#14b8a6","#f59e0b","#22c55e","#ef4444"
# PC
zone(110,430,"PC - Windows",BL)
step("1",135,95,"Your G-code",["G1 X10 Y5 F600","= go to X10 Y5 at 600 mm/min"],BL)
down(340,230,268)
step("2",268,115,"Mach3 plans the path",["Speeds up, cruises, slows down, then cuts the","move into small 4 ms slices:","slice 1: X +12 steps, Y +6 steps  |  slice 2: ..."],BL)
down(340,383,412)
step("3",412,105,"Esp32Motion.dll (this plugin)",["Packs the slices into numbered packets with a","CRC check. Stays about 80 ms ahead of the machine."],PU)
# cable
A(f'<line x1="340" y1="517" x2="340" y2="600" stroke="#94a3b8" stroke-width="10" stroke-linecap="round"/>')
A(f'<line x1="340" y1="517" x2="340" y2="600" stroke="#f59e0b" stroke-width="3" stroke-dasharray="8 6"/>')
A(f'<polygon points="331,598 349,598 340,612" fill="#f59e0b"/>')
text(362,553,"USB cable, 921600 baud",15,"#ffffff","bold")
text(362,575,"ESP32 confirms every packet (ack)",14,"#cbd5e1")
# ESP32
zone(630,460,"ESP32",TE)
step("4",655,100,"ESP32 receives",["Checks the CRC and the packet order, then puts","the slices in a queue (up to 1024 slices)."],TE)
down(340,755,785)
step("5",785,180,"Pulse interrupt (own core)",["200,000 times per second it spreads each slice's","steps evenly in time:"],TE)
# waveform
wx,wy=110,895
text(wx-6,wy+4,"STEP",13,"#5eead4","bold","end")
path=f"M{wx},{wy}"
x=wx
for i in range(12):
    path+=f" H{x+14} V{wy-18} H{x+20} V{wy}"; x+=38
path+=f" H{x}"
A(f'<path d="{path}" fill="none" stroke="#5eead4" stroke-width="2.5"/>')
text(wx-6,wy+40,"DIR",13,"#fcd34d","bold","end")
A(f'<path d="M{wx},{wy+36} H{wx+6} V{wy+18} H{x}" fill="none" stroke="#fcd34d" stroke-width="2.5"/>')
text(wx+14,wy+52,"high = forward, low = backward",12,"#94a3b8")
# safety
A(f'<rect x="60" y="990" width="560" height="80" rx="12" fill="#450a0a" stroke="{RD}" stroke-width="2.5"/>')
A(f'<circle cx="60" cy="1018" r="20" fill="{RD}" stroke="#0d1117" stroke-width="3"/>')
text(60,1025,"!",20,"#ffffff","bold","middle")
text(94,1024,"Safety lives here too",18,"#ffffff","bold")
text(94,1050,"Limit, E-stop or lost link: pulses stop in microseconds.",15,"#fecaca")
# machine
zone(1125,150,"Machine",GR)
down(340,965,990,TE)
A(f'<line x1="340" y1="1070" x2="340" y2="1140" stroke="{AM}" stroke-width="4"/>')
A(f'<polygon points="331,1138 349,1138 340,1152" fill="{AM}"/>')
step("6",1152,100,"Drivers move the motors",["Each STEP pulse = one (micro)step of the motor.","DIR chooses the direction."],GR)
# feedback lane
fx=710
A(f'<path d="M620,700 H{fx} V300 H632" fill="none" stroke="{GR}" stroke-width="4" stroke-dasharray="10 6"/>')
A(f'<polygon points="634,291 634,309 620,300" fill="{GR}"/>')
for i,l in enumerate(["Back to","Mach3","every","20 ms:","","position","inputs","MPG"]):
    text(fx+10+40, 335+i*20, l, 14, "#86efac" if i<4 else "#ffffff", "bold" if i>=5 else "normal","middle")
# switches into core 0
A(f'<rect x="648" y="855" width="140" height="70" rx="10" fill="#111827" stroke="#f97316" stroke-width="2.5"/>')
text(718,882,"Switches",15,"#ffffff","bold","middle")
text(718,904,"limits, home,",13,"#fdba74","normal","middle")
text(718,920,"E-stop, probe",13,"#fdba74","normal","middle")
A(f'<line x1="648" y1="890" x2="634" y2="890" stroke="#f97316" stroke-width="4"/>')
A(f'<polygon points="636,881 636,899 622,890" fill="#f97316"/>')
A('</svg>')
open(os.path.join(ROOT,"docs","how-it-works.svg"),"w").write("\n".join(o))
