"""Monitor F450 V5/V6 por UDP, solo lectura. Python 3 + Tkinter (sin pip)."""
import argparse
import math
import socket
import time

FIELDS = ('t_us,roll_abs,pitch_abs,roll_rel,pitch_rel,p_raw,q_raw,p_fil,q_fil,'
          'bias_p,bias_q,norma_g,R_factor,tauR,tauP,ch3,base,baseAplicada,'
          'm1,m2,m3,m4,factorRP,modo,motivo,ultimoFallo,ctrlOK,i2c,invalidas,'
          'edadCtrl_us,yaw_rel,r_raw,r_fil,tauY,saturado,armado,yaw_habilitado,'
          'factorRPY,ch5,rcOK,salud,req1,req2,req3,req4,delta1,delta2,delta3,'
          'delta4,gananciaRP').split(',')


def parse_packet(data):
    p = data.decode('ascii').strip().split(',')
    if len(p) != len(FIELDS)+1 or p[0] != 'F450V5':
        raise ValueError('Trama incompatible')
    v = [float(x) for x in p[1:]]
    if not all(math.isfinite(x) for x in v):
        raise ValueError('Dato no finito')
    r = dict(zip(FIELDS, v))
    if not all(1000 <= r[f'm{i}'] <= 2000 for i in range(1,5)):
        raise ValueError('PWM fuera de rango')
    return r


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--port', type=int, default=4210)
    ap.add_argument('--bind', default='0.0.0.0')
    ap.add_argument('--source', default='192.168.4.1', help='IP emisora del ESP32')
    args = ap.parse_args()
    if not 1 <= args.port <= 65535:
        ap.error('Puerto invalido')
    import tkinter as tk
    from tkinter import ttk, messagebox
    root = tk.Tk()
    root.title('F450 | PWM en vivo - solo lectura')
    root.geometry('980x720'); root.minsize(720,650)
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        sock.bind((args.bind,args.port))
        sock.setblocking(False)
    except OSError as exc:
        sock.close()
        messagebox.showerror('Puerto UDP ocupado',f'{exc}\nCierra monitor_wifi.py u otro visor y vuelve a abrir.')
        root.destroy(); return
    bg='#111827'; fg='#e5e7eb'; dim='#a5b4c5'
    root.configure(bg=bg)
    header=tk.Label(root,text='F450  /  MONITOR DE MOTORES',font=('Segoe UI',20,'bold'),bg=bg,fg=fg)
    header.pack(pady=(12,4))
    status=tk.Label(root,text='ESPERANDO TELEMETRIA',font=('Segoe UI',12,'bold'),bg=bg,fg='#fbbf24'); status.pack()
    diag=tk.Label(root,text='Conecta al WiFi F450-BANCO | UDP 4210',font=('Segoe UI',11),bg=bg,fg=fg,justify='center'); diag.pack(pady=5)
    canvas=tk.Canvas(root,bg=bg,highlightthickness=0); canvas.pack(fill='both',expand=True,padx=10)
    foot=tk.Label(root,text='PWM ordenado al ESC, no RPM ni empuje medido.  |  Sin control remoto.  |  Ensayo sin helices.',bg=bg,fg=dim,font=('Segoe UI',10)); foot.pack(pady=(2,8))
    last=None; received=bad=0; last_rx=None; source=''; start=time.monotonic(); hz=0; rate_start=start; rate_count=0
    modes={0:'PARADO',1:'MANUAL',2:'BACKSTEPPING'}
    # Layout fisico de la V5: frente arriba; izquierda y derecha del dron.
    motors=[(2,'DEL. IZQUIERDO',0,0),(1,'DEL. DERECHO',1,0),(3,'TRAS. IZQUIERDO',0,1),(4,'TRAS. DERECHO',1,1)]
    def draw(r):
        canvas.delete('all')
        w=max(700,canvas.winfo_width()); h=max(440,canvas.winfo_height())
        cw=(w-42)/2; ch=(h-70)/2
        canvas.create_text(w/2,12,text='FRENTE  ↑',fill=dim,font=('Segoe UI',11,'bold'))
        mean=sum(r[f'm{i}'] for i in range(1,5))/4 if r else 0
        scale=max(30, max((abs(r[f'm{i}']-mean) for i in range(1,5)),default=0)) if r else 30
        scale=math.ceil(scale/10)*10
        for i,name,col,row in motors:
            x=14+col*(cw+14); y=28+row*(ch+12)
            canvas.create_rectangle(x,y,x+cw,y+ch,fill='#1f2937',outline='#374151')
            canvas.create_text(x+12,y+17,text=f'M{i}   {name}',anchor='w',fill=fg,font=('Segoe UI',12,'bold'))
            pwm=r[f'm{i}'] if r else None; d=pwm-mean if r else 0
            canvas.create_text(x+12,y+47,text=f'{pwm:.0f} µs' if r else '— µs',anchor='w',fill=fg,font=('Segoe UI',22,'bold'))
            canvas.create_text(x+cw-12,y+47,text=f'{d:+.1f} µs vs media' if r else 'Sin datos',anchor='e',fill='#4ade80' if d>0 else '#60a5fa' if d<0 else dim,font=('Segoe UI',10,'bold'))
            l=x+13; rr=x+cw-13; by=y+74; mid=(l+rr)/2
            canvas.create_rectangle(l,by,rr,by+17,fill='#374151',outline='')
            if r:
                end=l+(rr-l)*(pwm-1000)/1000
                canvas.create_rectangle(l,by,end,by+17,fill='#38bdf8',outline='')
                if 1000<=r['baseAplicada']<=2000:
                    marker=l+(rr-l)*(r['baseAplicada']-1000)/1000
                    canvas.create_line(marker,by-3,marker,by+20,fill='#fde047',width=2)
            for xx,t in [(l,'1000'),(mid,'1500'),(rr,'2000')]:
                canvas.create_text(xx,by+28,text=t,fill=dim,font=('Segoe UI',9))
            dy=y+120
            canvas.create_rectangle(l,dy,rr,dy+16,fill='#374151',outline='')
            canvas.create_line(mid,dy-3,mid,dy+19,fill=fg)
            if r:
                ex=mid+(rr-l)/2*d/scale
                canvas.create_rectangle(min(mid,ex),dy,max(mid,ex),dy+16,fill='#4ade80' if d>=0 else '#60a5fa',outline='')
            canvas.create_text(l,dy+27,text=f'−{scale:.0f}',fill=dim,font=('Segoe UI',9)); canvas.create_text(rr,dy+27,text=f'+{scale:.0f}',fill=dim,font=('Segoe UI',9)); canvas.create_text(mid,dy+27,text='Δ vs media [µs]',fill=dim,font=('Segoe UI',9))
            detail=f'Solicitada {r[f"req{i}"]:+.1f}   |   Aplicada vs base {r[f"delta{i}"]:+.1f} µs' if r else 'Correccion solicitada / aplicada: —'
            canvas.create_text(x+12,y+ch-14,text=detail,anchor='w',fill=fg,font=('Segoe UI',10))
        if r:
            right=(r['m1']+r['m4'])/2; left=(r['m2']+r['m3'])/2
            front=(r['m1']+r['m2'])/2; rear=(r['m3']+r['m4'])/2
            txt=f'Media: {mean:.1f} µs    |    Derecha − izquierda: {right-left:+.1f} µs    |    Frente − atras: {front-rear:+.1f} µs'
        else: txt='Sin datos recientes: no se muestran valores antiguos como actuales.'
        canvas.create_text(w/2,h-15,text=txt,fill=fg,font=('Segoe UI',10,'bold'))
    def poll():
        nonlocal last,received,bad,last_rx,source,hz,rate_start,rate_count
        for _ in range(500):
            try: data,addr=sock.recvfrom(4096)
            except BlockingIOError: break
            except OSError: break
            if addr[0]!=args.source: continue
            try: r=parse_packet(data)
            except (ValueError,UnicodeError): bad+=1; continue
            last=r; last_rx=time.monotonic(); source=addr[0]; received+=1; rate_count+=1
        now=time.monotonic()
        if now-rate_start>=1:
            hz=rate_count/(now-rate_start); rate_count=0; rate_start=now
        live=last_rx is not None and now-last_rx<0.5
        if live:
            r=last; armed=bool(r['armado']); sat=bool(r['saturado']); valid=bool(r['ctrlOK'])
            status.config(text=f'EN LINEA  |  {"ARMADO" if armed else "DESARMADO"}  |  {modes.get(int(r["modo"]),"?")}  |  {"SATURACION" if sat else "Sin saturacion reportada"}',fg='#fbbf24' if sat or not valid else '#4ade80')
            angles=f'Roll {r["roll_rel"]:+.2f}°   Pitch {r["pitch_rel"]:+.2f}°   p {r["p_fil"]:+.1f}°/s   q {r["q_fil"]:+.1f}°/s' if valid else 'IMU/control invalido: actitud no disponible'
            diag.config(text=f'{angles}\nCH3 {r["ch3"]:.0f}   CH5 {r["ch5"]:.0f}   Base {r["base"]:.0f} → {r["baseAplicada"]:.0f} µs   |   RC {int(r["rcOK"])}  Control {int(r["ctrlOK"])}  Motivo {int(r["motivo"])}\n{source} | {hz:.1f} Hz recibidos | {received} paquetes | {bad} invalidos')
        else:
            status.config(text='SIN DATOS RECIENTES' if last_rx is not None else 'ESPERANDO TELEMETRIA',fg='#fbbf24')
            diag.config(text=f'Conecta al WiFi F450-BANCO | UDP {args.port} | Emisor {args.source}\nPaquetes: {received} | Invalidos: {bad}')
        draw(last if live else None)
        root.after(50,poll)
    def close():
        sock.close(); root.destroy()
    root.protocol('WM_DELETE_WINDOW',close)
    root.after(50,poll); root.mainloop()

if __name__=='__main__':
    main()
