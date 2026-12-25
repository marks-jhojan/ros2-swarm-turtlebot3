"""
registro.py — Escritura de los archivos de una corrida (lo usa mision.py).

Separado de mision.py para que la maquina de estados quede corta y facil de leer.
Archivos que genera en la carpeta de la corrida:
  senales.csv    una fila por robot y por muestra (pose real + comandos)
  opiniones.csv  cada opinion recibida (patrones de votacion y combinados)
  resumen.json   estado, motivo, version del codigo, parametros, metricas
"""
import csv
import json
import os
import subprocess


class Registro:

    def __init__(self, carpeta):
        self.carpeta = carpeta
        os.makedirs(carpeta, exist_ok=True)
        self.f_sen = open(os.path.join(carpeta, 'senales.csv'), 'w', newline='')
        self.w_sen = csv.writer(self.f_sen)
        self.w_sen.writerow(['t_sim', 'robot', 'x', 'y', 'yaw',
                             'drive_v', 'drive_w', 'cmd_v', 'cmd_w'])
        self.f_op = open(os.path.join(carpeta, 'opiniones.csv'), 'w', newline='')
        self.w_op = csv.writer(self.f_op)
        self.w_op.writerow(['t_sim', 'topico', 'robot', 'opinion'])
        self.abierto = True

    @staticmethod
    def _num(valor, formato='%.3f'):
        return '' if valor is None else formato % valor

    def fila(self, t, robot, pose, drive, cmd):
        """pose = (x, y, yaw); drive/cmd = Twist o None."""
        self.w_sen.writerow([
            '%.4f' % t, robot, '%.3f' % pose[0], '%.3f' % pose[1], '%.3f' % pose[2],
            self._num(drive.linear.x if drive else None), self._num(drive.angular.z if drive else None),
            self._num(cmd.linear.x if cmd else None), self._num(cmd.angular.z if cmd else None)])

    def opinion(self, t, topico, robot, valor):
        if self.abierto:
            self.w_op.writerow([self._num(t, '%.2f'), topico, robot, valor])

    def cerrar(self):
        if self.abierto:
            self.abierto = False
            self.f_sen.close()
            self.f_op.close()

    def resumen(self, datos):
        with open(os.path.join(self.carpeta, 'resumen.json'), 'w') as f:
            json.dump(datos, f, indent=2, ensure_ascii=False)


def volcar_parametros(carpeta, nodos, espera_max_s=8.0, en_paralelo=8):
    """Guarda los parametros efectivos de cada nodo con 'ros2 param dump'.

    Los volcados se hacen en paralelo (cada 'ros2 param dump' tarda ~1-2 s en arrancar) y cada
    uno tiene un reintento. Devuelve {nodo: 'ok' | 'fallo: ...'} para dejar constancia en el resumen.
    """
    from concurrent.futures import ThreadPoolExecutor
    destino = os.path.join(carpeta, 'parametros')
    os.makedirs(destino, exist_ok=True)

    def volcar(nodo):
        estado = 'fallo: sin intentar'
        for _ in (1, 2):                        # un reintento: a veces el servicio aun no responde
            try:
                r = subprocess.run(['ros2', 'param', 'dump', nodo, '--output-dir', destino],
                                   stdout=subprocess.DEVNULL, stderr=subprocess.PIPE, timeout=espera_max_s)
                estado = 'ok' if r.returncode == 0 else 'fallo: ' + r.stderr.decode()[-200:].strip()
            except subprocess.TimeoutExpired:
                estado = 'fallo: sin respuesta en %.0f s' % espera_max_s
            if estado == 'ok':
                break
        return nodo, estado

    with ThreadPoolExecutor(max_workers=en_paralelo) as grupo:
        return dict(grupo.map(volcar, nodos))


def version_codigo(workspace):
    """Commit de git del workspace y si habia cambios sin registrar.

    Si no hay repositorio git (ejecucion desde el ZIP), usa VERSION.txt y deja los cambios
    como 'desconocido'.
    """
    if not os.path.isdir(os.path.join(workspace, '.git')):
        try:
            return {'commit': open(os.path.join(workspace, 'VERSION.txt')).read().split()[1],
                    'cambios_sin_commit': 'desconocido (sin git)'}
        except (OSError, IndexError):
            return {'commit': None, 'cambios_sin_commit': 'desconocido (sin git ni VERSION.txt)'}
    try:
        rev = subprocess.run(['git', '-C', workspace, 'rev-parse', '--short', 'HEAD'],
                             stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, timeout=5
                             ).stdout.decode().strip()
        sucio = subprocess.run(['git', '-C', workspace, 'status', '--porcelain', '--', 'src', 'proyecto'],
                               stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, timeout=5
                               ).stdout.decode().strip()
        return {'commit': rev or None, 'cambios_sin_commit': bool(sucio)}
    except (OSError, subprocess.TimeoutExpired):
        return {'commit': None, 'cambios_sin_commit': None}
