#!/usr/bin/env python3
"""
Interfaz Gráfica de Telemetría del Robot (Arduino + PySerial)

Este programa muestra en tiempo real la información enviada por el Arduino:
- Estado de los motores (adelante / atrás / detenido)
- Magnitudes PWM y direcciones
- Flechas visuales del movimiento del robot
- Gráficas en vivo con matplotlib para analizar v (avance) y w (giro)

Requisitos:
    pip install pyserial matplotlib
"""

import argparse, queue, re, sys, threading, time, math, json, collections

# --- Tkinter para GUI ---
try:
    import tkinter as tk
    from tkinter import ttk
except Exception:
    print("Tkinter no disponible. Instala python3-tk.", file=sys.stderr); raise

# --- PySerial para leer datos desde Arduino ---
try:
    import serial
    from serial.tools import list_ports
except Exception:
    serial = None  # Permite simular si no hay conexión

# --- Matplotlib para las gráficas en vivo ---
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
import matplotlib.pyplot as plt

# Expresión regular para compatibilidad con formato antiguo (no JSON)
LEGACY_RE = re.compile(
    r"CH1:(?P<ch1>\d+)\s+CH2:(?P<ch2>\d+)\s+v:(?P<v>-?\d+\.\d+)"
    r"\s+w:(?P<w>-?\d+\.\d+)\s+Lspwm:(?P<lspwm>-?\d+(?:\.\d+)?)\s+Rspwm:(?P<rspwm>-?\d+(?:\.\d+)?)"
    r"\s+L\((?P<ldir>[FBN])\):(?P<lmag>\d+)\s+R\((?P<rdir>[FBN])\):(?P<rmag>\d+)"
    r"\s+PWM UL/LL/UR/LR:\s+(?P<ul>\d+)/(?P<ll>\d+)/(?P<ur>\d+)/(?P<lr>\d+)"
)

# Intenta detectar automáticamente el puerto serie del Arduino
def port_guess():
    if list_ports is None: return None
    ports = list(list_ports.comports())
    if not ports: return None
    for p in ports:
        if 'Arduino' in p.description or 'ttyUSB' in p.device or 'ttyACM' in p.device:
            return p.device
    return ports[0].device

# ============================================================
# Clase que maneja la lectura del puerto serie (en hilo aparte)
# ============================================================
class SerialReader(threading.Thread):
    def __init__(self, port, baud, out_queue, simulate=False):
        super().__init__(daemon=True)
        self.port, self.baud, self.out_queue, self.simulate = port, baud, out_queue, simulate
        self._stop = threading.Event()

    def stop(self): self._stop.set()

    def run(self):
        # Si está en modo simulación, genera datos falsos
        if self.simulate or serial is None:
            self._simulate(); return
        try:
            # Abre el puerto serie
            with serial.Serial(self.port, self.baud, timeout=1) as ser:
                ser.reset_input_buffer()
                buf = ""
                while not self._stop.is_set():
                    # Lee caracteres y acumula líneas completas
                    chunk = ser.read(ser.in_waiting or 1).decode('utf-8', errors='ignore')
                    if not chunk:
                        time.sleep(0.005); continue
                    buf += chunk
                    while '\n' in buf:
                        line, buf = buf.split('\n', 1)
                        line = line.strip()
                        if line: self.out_queue.put(line)
        except Exception:
            self._simulate()

    # Modo simulación: genera datos de ejemplo
    def _simulate(self):
        t = 0.0
        while not self._stop.is_set():
            v = 0.8 * (0.5 + 0.5 * math.sin(t))
            w = 1.0 * math.sin(t / 2.3)
            left  = v * 220 - max(-1,min(1,w)) * 100
            right = v * 220 + max(-1,min(1,w)) * 100
            data = {
                "ch1": 500, "ch2": 400, "v": round(v,3), "w": round(w,3),
                "lspwm": round(left,1), "rspwm": round(right,1),
                "ldir": "F" if left >= 0 else "B", "lmag": abs(int(left)),
                "rdir": "F" if right >= 0 else "B", "rmag": abs(int(right)),
                "ul": abs(int(left)), "ll": abs(int(left)),
                "ur": abs(int(right)), "lr": abs(int(right))
            }
            # Encola la línea como si viniera del Arduino
            self.out_queue.put("TEL: " + json.dumps(data))
            t += 0.12
            time.sleep(0.06)

# ============================================================
# Clase principal de la interfaz gráfica
# ============================================================
class RobotGUI:
    def __init__(self, root):
        self.root = root
        self.root.title("Telemetría del Robot Diferencial")
        self.queue = queue.Queue()

        # --- Barra superior con estado ---
        top = ttk.Frame(root); top.pack(fill='x', padx=10, pady=6)
        self.status_var = tk.StringVar(value="Desconectado")
        ttk.Label(top, textvariable=self.status_var).pack(side='left')
        ttk.Label(top, text="  Leyenda: verde=adelante, rojo=atrás, gris=detenido", foreground="#bbb").pack(side='right')

        # --- División principal ---
        main = ttk.Frame(root); main.pack(fill='both', expand=True)
        viz_frame = ttk.Frame(main); viz_frame.grid(row=0, column=0, sticky="nsew", padx=(10,5), pady=8)
        charts_frame = ttk.Frame(main); charts_frame.grid(row=0, column=1, sticky="nsew", padx=(5,10), pady=8)
        main.columnconfigure(0, weight=1); main.columnconfigure(1, weight=1)
        main.rowconfigure(0, weight=1)

        # --- Canvas (visualización del robot) ---
        self.canvas = tk.Canvas(viz_frame, width=660, height=420, bg="#111")
        self.canvas.pack(fill='both', expand=True)

        # Cuerpo del robot
        self.body = self.canvas.create_rectangle(190, 90, 470, 310, outline="#aaa", width=2)

        # Posiciones de las ruedas
        self.wheel_coords = {'UL': (190,90), 'UR': (470,90), 'LL': (190,310), 'LR': (470,310)}
        self.wheels, self.wheel_tris = {}, {}
        for name,(x,y) in self.wheel_coords.items():
            # Dibuja la rueda y su flecha de movimiento
            self.wheels[name] = self.canvas.create_oval(x-18, y-18, x+18, y+18, fill="#333", outline="#777", width=2)
            self.wheel_tris[name] = self.canvas.create_polygon(x, y-28, x-8, y-12, x+8, y-12, fill="#2ecc71", outline="")
            self.canvas.create_text(x, y+30, text=name, fill="#bbb", font=("TkDefaultFont", 9, "bold"))

        # Flechas grandes: adelante/atrás y izquierda/derecha
        self.arrow_fb = self.canvas.create_polygon(0,0, 0,0, 0,0, fill="#2b9", outline="")
        self.arrow_lr = self.canvas.create_polygon(0,0, 0,0, 0,0, fill="#2b9", outline="")

        # Barras laterales de magnitud PWM
        self.barL_box = self.canvas.create_rectangle(120,110,150,290, outline="#666")
        self.barR_box = self.canvas.create_rectangle(510,110,540,290, outline="#666")
        self.barL_fill = self.canvas.create_rectangle(121,200,149,200, fill="#2b9", outline="")
        self.barR_fill = self.canvas.create_rectangle(511,200,539,200, fill="#2b9", outline="")
        self.canvas.create_text(135, 300, text="L", fill="#bbb")
        self.canvas.create_text(525, 300, text="R", fill="#bbb")

        # Texto inferior con datos
        self.text = self.canvas.create_text(330, 380, text="", fill="#ddd", font=("TkDefaultFont", 10))

        # --- Configurar las gráficas ---
        self.hist_len = 300  # puntos en memoria (~15s a 50 ms)
        self.t_hist = collections.deque(maxlen=self.hist_len)
        self.v_hist = collections.deque(maxlen=self.hist_len)
        self.w_hist = collections.deque(maxlen=self.hist_len)
        self.lrL_hist = collections.deque(maxlen=self.hist_len)
        self.lrR_hist = collections.deque(maxlen=self.hist_len)
        self._start_time = time.time()

        # Gráfica 1: v y w
        fig1 = plt.Figure(figsize=(4.2, 2.1), dpi=100)
        self.ax1 = fig1.add_subplot(111)
        self.ax1.set_title("v y w (normalizados)")
        self.ax1.set_ylim(-1.2, 1.2)
        self.ax1.set_xlim(0, 15)
        self.ax1.grid(True)
        (self.line_v,) = self.ax1.plot([], [], label="v")
        (self.line_w,) = self.ax1.plot([], [], label="w")
        self.ax1.legend(loc="upper right")
        self.canvas_fig1 = FigureCanvasTkAgg(fig1, master=charts_frame)
        self.canvas_fig1.get_tk_widget().pack(fill='x', pady=(0,8))

        # Gráfica 2: PWM de izquierda y derecha
        fig2 = plt.Figure(figsize=(4.2, 2.1), dpi=100)
        self.ax2 = fig2.add_subplot(111)
        self.ax2.set_title("PWM Izquierda / Derecha")
        self.ax2.set_ylim(0, 230)
        self.ax2.set_xlim(0, 15)
        self.ax2.grid(True)
        (self.line_l,) = self.ax2.plot([], [], label="L")
        (self.line_r,) = self.ax2.plot([], [], label="R")
        self.ax2.legend(loc="upper right")
        self.canvas_fig2 = FigureCanvasTkAgg(fig2, master=charts_frame)
        self.canvas_fig2.get_tk_widget().pack(fill='x')

        # Estado inicial
        self.state = {k:v for k,v in dict(v=0.0,w=0.0,Lspwm=0.0,Rspwm=0.0,ldir='N',rdir='N',lmag=0,rmag=0,UL=0,LL=0,UR=0,LR=0,ch1=500,ch2=500).items()}

        # Inicia el ciclo de actualización
        self.root.after(50, self._poll_queue)
        self.root.bind("<Key-q>", lambda e: self.root.quit())

    # Función para actualizar el texto de estado
    def set_status(self, text): self.status_var.set(text)
    def get_queue(self): return self.queue

    # Lee datos de la cola periódicamente
    def _poll_queue(self):
        try:
            while True:
                line = self.queue.get_nowait()
                self._handle_line(line)
        except queue.Empty:
            pass
        self._draw()
        self._update_charts()
        self.root.after(50, self._poll_queue)

    # Procesa cada línea recibida (JSON o formato antiguo)
    def _handle_line(self, line:str):
        line = line.strip()
        if line.startswith("TEL:"):
            try:
                payload = line.split("TEL:",1)[1].strip()
                d = json.loads(payload)
                s = self.state
                s['ch1'] = int(d.get('ch1', s['ch1'])); s['ch2'] = int(d.get('ch2', s['ch2']))
                s['v'] = float(d.get('v', s['v']));     s['w'] = float(d.get('w', s['w']))
                s['Lspwm'] = float(d.get('lspwm', s['Lspwm'])); s['Rspwm'] = float(d.get('rspwm', s['Rspwm']))
                s['ldir'] = str(d.get('ldir', s['ldir']))[0].upper(); s['rdir'] = str(d.get('rdir', s['rdir']))[0].upper()
                s['lmag'] = int(d.get('lmag', s['lmag'])); s['rmag'] = int(d.get('rmag', s['rmag']));
                s['UL'] = int(d.get('ul', s['UL'])); s['LL'] = int(d.get('ll', s['LL'])); s['UR'] = int(d.get('ur', s['UR'])); s['LR'] = int(d.get('lr', s['LR']))
                return
            except Exception:
                pass
        # compatibilidad con formato viejo
        m = LEGACY_RE.search(line)
        if not m: return
        gd = m.groupdict()
        try:
            s = self.state
            s['ch1'] = int(gd['ch1']); s['ch2'] = int(gd['ch2'])
            s['v'] = float(gd['v']);   s['w'] = float(gd['w'])
            s['Lspwm'] = float(gd['lspwm']); s['Rspwm'] = float(gd['rspwm'])
            s['ldir'] = gd['ldir']; s['rdir'] = gd['rdir']
            s['lmag'] = int(gd['lmag']); s['rmag'] = int(gd['rmag'])
            s['UL'] = int(gd['ul']); s['LL'] = int(gd['ll']); s['UR'] = int(gd['ur']); s['LR'] = int(gd['lr'])
        except Exception:
            pass

    # Dibuja el estado actual del robot
    def _draw(self):
        s = self.state
        # Flecha vertical (avance/retroceso)
        cx = 330; top_y = 80; bottom_y = 320
        size_fb = max(0.0, min(1.0, abs(s['v']))) * 70 + 12
        if s['v'] > 0.04:  # Avanza
            x1,y1 = cx, top_y - size_fb; x2,y2 = cx-16, top_y - size_fb + 26; x3,y3 = cx+16, top_y - size_fb + 26; color="#2b9"
        elif s['v'] < -0.04:  # Retrocede
            x1,y1 = cx, bottom_y + size_fb; x2,y2 = cx-16, bottom_y + size_fb - 26; x3,y3 = cx+16, bottom_y + size_fb - 26; color="#2b9"
        else:
            x1,y1 = cx, top_y - 8; x2,y2 = cx-6, top_y + 4; x3,y3 = cx+6, top_y + 4; color="#555"
        self.canvas.coords(self.arrow_fb, x1,y1, x2,y2, x3,y3); self.canvas.itemconfig(self.arrow_fb, fill=color)

        # Flecha horizontal (giro)
        mid_y = 200
        size_lr = max(0.0, min(1.0, abs(s['w']))) * 70 + 12
        if s['w'] > 0.04:  # Gira izquierda
            x1,y1 = 190 - size_lr, mid_y; x2,y2 = 190 - size_lr + 26, mid_y - 16; x3,y3 = 190 - size_lr + 26, mid_y + 16; color="#2b9"
        elif s['w'] < -0.04:  # Gira derecha
            x1,y1 = 470 + size_lr, mid_y; x2,y2 = 470 + size_lr - 26, mid_y - 16; x3,y3 = 470 + size_lr - 26, mid_y + 16; color="#2b9"
        else:
            x1,y1 = 330 - 8, mid_y; x2,y2 = 330 + 4, mid_y - 6; x3,y3 = 330 + 4, mid_y + 6; color="#555"
        self.canvas.coords(self.arrow_lr, x1,y1, x2,y2, x3,y3); self.canvas.itemconfig(self.arrow_lr, fill=color)

        # Colores de las ruedas según dirección
        side_dir = {'L': s['ldir'], 'R': s['rdir']}
        per_wheel_mag = {'UL': s['UL'], 'LL': s['LL'], 'UR': s['UR'], 'LR': s['LR']}
        for name in ['UL','UR','LL','LR']:
            side = 'L' if name.endswith('L') else 'R'
            d = side_dir[side]; mag = per_wheel_mag[name]
            if d == 'F' and mag > 2:
                color="#2ecc71"; tri=self._tri_pts(self.wheel_coords[name], up=True)
            elif d == 'B' and mag > 2:
                color="#e74c3c"; tri=self._tri_pts(self.wheel_coords[name], up=False)
            else:
                color="#444"; tri=self._tri_pts(self.wheel_coords[name], up=True, tiny=True)
            self.canvas.itemconfig(self.wheels[name], fill=color); self.canvas.coords(self.wheel_tris[name], *tri)

        # Actualiza barras de PWM
        self._update_bar(self.barL_fill, self.barL_box, s['lmag'])
        self._update_bar(self.barR_fill, self.barR_box, s['rmag'])

        # Texto inferior con toda la información
        move = "STOP"
        if s['v'] > 0.05: move = "FORWARD"
        elif s['v'] < -0.05: move = "REVERSE"
        turn = "STRAIGHT"
        if s['w'] > 0.05: turn = "LEFT"
        elif s['w'] < -0.05: turn = "RIGHT"
        txt = f"CH1:{s['ch1']}  CH2:{s['ch2']}   v:{s['v']:.2f}  w:{s['w']:.2f}   L({s['ldir']}):{s['lmag']}  R({s['rdir']}):{s['rmag']}   UL/LL/UR/LR: {s['UL']}/{s['LL']}/{s['UR']}/{s['LR']}   |  MOVE: {move}   TURN: {turn}"
        self.canvas.itemconfig(self.text, text=txt)

    # Dibuja el triángulo de dirección de las ruedas
    def _tri_pts(self, center, up=True, tiny=False):
        x,y = center
        if up: return (x, y-28, x-8, y-12, x+8, y-12) if not tiny else (x, y-22, x-5, y-12, x+5, y-12)
        else:  return (x, y+28, x-8, y+12, x+8, y+12) if not tiny else (x, y+22, x-5, y+12, x+5, y+12)

    # Actualiza la altura de la barra de PWM
    def _update_bar(self, rect, box, mag):
        x1,y1,x2,y2 = self.canvas.coords(box)
        max_mag = 220.0
        frac = max(0.0, min(1.0, mag / max_mag))
        filled = (y2 - (y2-y1)*frac)
        self.canvas.coords(rect, x1+1, filled, x2-1, y2-1)

    # Actualiza las gráficas de tiempo real
    def _update_charts(self):
        t = time.time() - self._start_time
        s = self.state
        self.t_hist.append(t)
        self.v_hist.append(max(-1.0, min(1.0, s['v'])))
        self.w_hist.append(max(-1.0, min(1.0, s['w'])))
        self.lrL_hist.append(s['lmag'])
        self.lrR_hist.append(s['rmag'])

        # Mantiene el eje X en los últimos 15s
        t0 = max(0.0, t - 15.0)
        self.ax1.set_xlim(t0, t0 + 15.0)
        self.ax2.set_xlim(t0, t0 + 15.0)

        # Actualiza líneas
        self.line_v.set_data(self.t_hist, self.v_hist)
        self.line_w.set_data(self.t_hist, self.w_hist)
        self.line_l.set_data(self.t_hist, self.lrL_hist)
        self.line_r.set_data(self.t_hist, self.lrR_hist)

        # Redibuja
        self.canvas_fig1.draw()
        self.canvas_fig2.draw()

# ============================================================
# Función principal
# ============================================================
def main():
    parser = argparse.ArgumentParser(description="GUI de telemetría para robot diferencial")
    parser.add_argument("--port", type=str, default=None)
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--simulate", action="store_true")
    args = parser.parse_args()

    # Si no se especifica puerto, intenta detectar automáticamente
    if args.port is None and not args.simulate:
        try:
            from serial.tools import list_ports
            ports = list(list_ports.comports())
            args.port = ports[0].device if ports else None
        except Exception:
            args.port = None

    root = tk.Tk()
    gui = RobotGUI(root)

    # Configura lector serie o modo simulación
    if args.simulate or serial is None or args.port is None:
        gui.set_status("SIMULACIÓN (sin puerto serie)")
        sr = SerialReader(None, args.baud, gui.get_queue(), simulate=True)
    else:
        gui.set_status(f"Serial: {args.port} @ {args.baud}")
        sr = SerialReader(args.port, args.baud, gui.get_queue(), simulate=False)

    # Ejecuta hilo de lectura
    sr.start()
    try:
        root.mainloop()
    finally:
        sr.stop(); time.sleep(0.1)

if __name__ == "__main__":
    main()
