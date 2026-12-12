"""F450 V5: monitor UDP de solo lectura. Python 3.10+ / matplotlib."""
import argparse
import csv
import math
import socket
import time
from collections import deque
from datetime import datetime
from pathlib import Path

FIELDS = ('t_us,roll_abs,pitch_abs,roll_rel,pitch_rel,p_raw,q_raw,p_fil,q_fil,'
          'bias_p,bias_q,norma_g,R_factor,tauR,tauP,ch3,base,baseAplicada,'
          'm1,m2,m3,m4,factorRP,modo,motivo,ultimoFallo,ctrlOK,i2c,invalidas,'
          'edadCtrl_us,yaw_rel,r_raw,r_fil,tauY,saturado,armado,yaw_habilitado,'
          'factorRPY,ch5,rcOK,salud,req1,req2,req3,req4,delta1,delta2,delta3,'
          'delta4,gananciaRP').split(',')


def parse_packet(data):
    parts = data.decode('ascii').strip().split(',')
    if parts[0] != 'F450V5' or len(parts) != len(FIELDS) + 1:
        raise ValueError('Trama incompatible')
    values = [float(x) for x in parts[1:]]
    if not all(map(math.isfinite, values)):
        raise ValueError('Trama no finita')
    return dict(zip(FIELDS, values))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port', type=int, default=4210)
    parser.add_argument('--bind', default='0.0.0.0', help='IP local de escucha')
    parser.add_argument('--window', type=float, default=20, help='Ventana en segundos')
    parser.add_argument('--csv', type=Path, help='Destino CSV (por defecto: registros/)')
    parser.add_argument('--no-log', action='store_true')
    args = parser.parse_args()
    if args.window <= 0 or not 1 <= args.port <= 65535:
        parser.error('Ventana positiva y puerto 1..65535 requeridos')
    import matplotlib.pyplot as plt
    from matplotlib.animation import FuncAnimation
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        sock.bind((args.bind, args.port))
    except OSError as e:
        sock.close()
        raise SystemExit(f'No se pudo abrir UDP {args.port}: {e}')
    sock.setblocking(False)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 262144)
    fh = None
    writer = None
    if not args.no_log:
        path = args.csv or Path('registros') / ('F450_' + datetime.now().strftime('%Y%m%d_%H%M%S_%f') + '.csv')
        path.parent.mkdir(parents=True, exist_ok=True)
        fh = path.open('w', newline='', encoding='utf-8')
        writer = csv.writer(fh)
        writer.writerow(['pc_elapsed_s', 'origen'] + FIELDS)
        print('Guardando:', path.resolve())
    print(f'Escuchando UDP {args.bind}:{args.port}. Conecte a F450-BANCO.')
    start = time.monotonic()
    history = deque(maxlen=max(100, int(args.window * 50)))
    fig, axs = plt.subplots(3, 2, figsize=(13, 9), sharex=True)
    fig.canvas.manager.set_window_title('F450 V5 | Monitor WiFi (solo lectura)')
    fig.subplots_adjust(top=.83, bottom=.08, hspace=.35, wspace=.27)
    status = fig.text(.02, .97, 'Esperando paquetes del ESP32...', va='top', fontsize=10)
    groups = [
        ('PWM ordenado a ESC [µs]', ['m1','m2','m3','m4','baseAplicada']),
        ('Corrección por motor [µs]', ['req1','req2','req3','req4','delta1','delta2','delta3','delta4']),
        ('Error angular y yaw integrado [°]', ['roll_rel','pitch_rel','yaw_rel']),
        ('Torque calculado [N·m]', ['tauR','tauP','tauY']),
        ('Velocidad angular [°/s]', ['p_raw','q_raw','r_raw','p_fil','q_fil','r_fil']),
        ('Diagnóstico IMU / saturación', ['norma_g','R_factor','saturado'])]
    colors = ['tab:blue','tab:orange','tab:green','tab:red']
    lines = {}
    for ax, (title, fields) in zip(axs.flat, groups):
        ax.set_title(title, fontsize=10)
        ax.grid(alpha=.25)
        for i, field in enumerate(fields):
            kwargs = {}
            if field.startswith(('req','delta')):
                kwargs = dict(color=colors[(int(field[-1])-1)], linestyle='--' if field.startswith('req') else '-')
            elif field == 'baseAplicada':
                kwargs = dict(color='black', linestyle=':')
            lines[field], = ax.plot([], [], label=field, linewidth=1.3, **kwargs)
        ax.legend(loc='upper right', fontsize=7, ncol=2)
    axs[2,0].set_xlabel('Tiempo de recepción [s]')
    axs[2,1].set_xlabel('Tiempo de recepción [s]')
    axs[0,0].set_ylim(980,1320)
    last_rx = None
    count = bad = 0
    last = None
    source = ''
    last_flush = start
    def update(_):
        nonlocal last_rx, count, bad, last, source, last_flush
        for _ in range(500):
            try:
                data, addr = sock.recvfrom(4096)
            except BlockingIOError:
                break
            try:
                row = parse_packet(data)
            except (UnicodeError, ValueError):
                bad += 1
                continue
            now = time.monotonic()
            last_rx = now; last = row; source = addr[0]; count += 1
            t = now - start
            history.append((t,row))
            if writer:
                writer.writerow([f'{t:.6f}', source] + [row[k] for k in FIELDS])
        now = time.monotonic()
        elapsed = now-start
        if fh and now-last_flush >= 1:
            fh.flush(); last_flush = now
        while history and history[0][0] < elapsed-args.window:
            history.popleft()
        if last is None:
            status.set_text(f'Esperando UDP {args.port} | Conecte a F450-BANCO | Tramas inválidas: {bad}')
        else:
            age = now-last_rx
            link = 'EN LÍNEA' if age < .5 else 'SIN DATOS RECIENTES'
            status.set_color('black' if age < .5 else 'red')
            modes = {0:'PARADO',1:'MANUAL',2:'BACKSTEPPING'}
            mode = modes.get(int(last['modo']),'?')
            status.set_text(f'{link} | {source} | {count} tramas | inválidas {bad} | edad red {age:.2f} s\n'
                            f'Modo {mode} | Armado {int(last["armado"])} | RC {int(last["rcOK"])} | Control {int(last["ctrlOK"])} | Salud {int(last["salud"])} | Motivo {int(last["motivo"])} | Saturación {int(last["saturado"])}\n'
                            f'CH3 {last["ch3"]:.0f} | CH5 {last["ch5"]:.0f} | Base {last["base"]:.0f} → {last["baseAplicada"]:.0f} µs | Ganancia RP {last["gananciaRP"]:.0f} µs/N·m | Yaw físico {int(last["yaw_habilitado"])}\n'
                            f'PWM: M1 {last["m1"]:.0f}  M2 {last["m2"]:.0f}  M3 {last["m3"]:.0f}  M4 {last["m4"]:.0f} µs | I2C {int(last["i2c"])} | Edad control {last["edadCtrl_us"]/1000:.1f} ms')
        x = [t for t,_ in history]
        for field, line in lines.items():
            # No graficar estimación/torque como válidos cuando ctrlOK=0.
            is_est = field in {'roll_rel','pitch_rel','yaw_rel','tauR','tauP','tauY','p_raw','q_raw','r_raw','p_fil','q_fil','r_fil'}
            line.set_data(x, [r[field] if not is_est or r['ctrlOK'] else math.nan for _,r in history])
        for i, ax in enumerate(axs.flat):
            ax.set_xlim(max(0,elapsed-args.window), max(args.window,elapsed))
            if i:
                ax.relim(); ax.autoscale_view(scalex=False,scaley=True)
        return list(lines.values())
    animation = FuncAnimation(fig, update, interval=100, cache_frame_data=False)
    try:
        plt.show()
    finally:
        sock.close()
        if fh: fh.close()
    return animation

if __name__ == '__main__':
    main()
