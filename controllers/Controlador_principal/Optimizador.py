"""Optimizador de trayectoria para el dron Crazyflie en Webots R2025a.

Este script genera una trayectoria inicial, lanza simulaciones en Webots y
optimiza los waypoints con el método COBYLA para maximizar la calidad de las
fotografías capturadas por la cámara del dron (evaluadas mediante YOLO),
respetando restricciones geométricas del entorno.
"""

import csv
import json
import math as mt
import os
import shutil
import subprocess

import numpy as np
from scipy.optimize import minimize

from graficas import Graficar_trayectoria, graficas_finales
from trayectoria import control_trayectoria
from yolo_detector import YoloDetector


# --------------------- Rutas y configuración --------------------- #
DIR_CONTROLADOR = os.path.dirname(os.path.abspath(__file__))
RUTA_BASE = os.path.abspath(os.path.join(DIR_CONTROLADOR, "..", ".."))
RUTA_RESULTADOS = os.path.join(RUTA_BASE, "Resultados")
RUTA_HISTORIAL = os.path.join(RUTA_RESULTADOS, "historial_evaluaciones.csv")
RUTA_HISTORIA = os.path.join(RUTA_RESULTADOS, "Historial_rutas")
RUTA_CONVERGENCIA = os.path.join(RUTA_RESULTADOS, "convergencia.png")
RUTA_MISION = os.path.join(RUTA_BASE, "mision.json")
RUTA_REPORTE = os.path.join(RUTA_BASE, "reporte_vuelo.json")
RUTA_MUNDO = os.path.join(RUTA_BASE, "worlds", "crazyflie.wbt")

# Centro del objetivo y restricciones de la zona de vuelo
POS_OBJ_X, POS_OBJ_Y = 1.0, 1.0

# Constantes del optimizador
ALTURA_VUELO = 0.45
RADIO_MIN = 1.8
RADIO_MAX = 4.5
RADIO_OBSTACULO = 1.75
DIST_MIN_ENTRE_WP = 0.5
DIST_MAX_ENTRE_WP = 2.5
MAX_ITER = 120


def _buscar_webots():
    """Devuelve la ruta del ejecutable de Webots o el comando 'webots' por defecto."""
    candidatos = [
        "/usr/local/webots/msys64/mingw64/bin/webots.exe",
        "/usr/local/webots/bin/webots.exe",
        "/usr/local/webots/msys64/mingw64/bin/webotsw.exe",
        "/usr/local/webots/bin/webotsw.exe",
    ]
    for r in candidatos:
        if os.path.exists(r):
            return r
    return "webots"


WEBOTS_PATH = _buscar_webots()


def _preparar_directorios():
    """Crea los directorios de resultados y deja la carpeta de historial vacía."""
    os.makedirs(RUTA_RESULTADOS, exist_ok=True)
    if os.path.exists(RUTA_HISTORIA):
        try:
            shutil.rmtree(RUTA_HISTORIA, ignore_errors=True)
        except OSError:
            os.chmod(RUTA_HISTORIA, 0o777)
            shutil.rmtree(RUTA_HISTORIA, ignore_errors=True)
    os.makedirs(RUTA_HISTORIA, mode=0o777, exist_ok=True)


# --------------------- Estado global --------------------- #
DETECTOR = YoloDetector()
TRAY_OBJ = control_trayectoria()
CONTADOR = 0
COSTOS = []


# --------------------- Función de costo --------------------- #
def fun_costo(waypoints):
    """Evalúa una propuesta de waypoints ejecutando la simulación en Webots.

    El costo combina:
      * puntaje YOLO (maximizar) -> término negativo
      * penalización por salir del anillo [RADIO_MIN, RADIO_MAX]
      * penalización por cercanía entre waypoints
      * penalización por segmentos demasiado largos
      * penalización por acercarse al obstáculo central
      * distancia teórica recorrida
      * tiempo de vuelo
    """
    global CONTADOR
    CONTADOR += 1
    print(f"Evaluacion no: {CONTADOR}")

    peso_fotos = 3.2
    peso_dist = 0.5
    peso_tiempo = 0.2

    wp_xy = np.reshape(waypoints, (-1, 2)).tolist()

    wp = []
    wp_guardar = []
    penalizacion_radio = 0.0
    penalizacion_dmax = 0.0

    for i, xy in enumerate(wp_xy):
        x, y = xy[0], xy[1]
        z = ALTURA_VUELO

        r = mt.sqrt((x - POS_OBJ_X) ** 2 + (y - POS_OBJ_Y) ** 2)
        if r < RADIO_MIN:
            penalizacion_radio += abs(RADIO_MIN - r) * 500.0
        elif r > RADIO_MAX:
            penalizacion_radio += abs(RADIO_MAX - r) * 500.0

        if i > 0:
            x_prev, y_prev = wp_xy[i - 1]
            dist_prev = mt.sqrt((x - x_prev) ** 2 + (y - y_prev) ** 2)
            if dist_prev > DIST_MAX_ENTRE_WP:
                penalizacion_dmax += (dist_prev - DIST_MAX_ENTRE_WP) * 100.0

        yaw = mt.atan2(POS_OBJ_Y - y, POS_OBJ_X - x)
        wp.append([x, y, z])
        wp_guardar.extend([x, y, z, yaw])

    distancia_teorica = 0.0
    for i in range(len(wp) - 1):
        distancia_teorica += mt.sqrt(
            (wp[i + 1][0] - wp[i][0]) ** 2 + (wp[i + 1][1] - wp[i][1]) ** 2
        )
    distancia_teorica += mt.sqrt((wp[0][0] - wp[-1][0]) ** 2 + (wp[0][1] - wp[-1][1]) ** 2)

    penalizacion_distancia = 0.0
    for i in range(len(wp)):
        for j in range(i + 1, len(wp)):
            di = mt.sqrt((wp[i][0] - wp[j][0]) ** 2 + (wp[i][1] - wp[j][1]) ** 2)
            if di < DIST_MIN_ENTRE_WP:
                penalizacion_distancia += (DIST_MIN_ENTRE_WP - di) * 500.0

    wp_con_inicio = [[-2.0, -2.0, 0.85]] + wp + [wp[0]]
    for i in range(len(wp_con_inicio) - 1):
        p1 = wp_con_inicio[i]
        p2 = wp_con_inicio[i + 1]
        x1, y1 = p1[0], p1[1]
        x2, y2 = p2[0], p2[1]
        dx = x2 - x1
        dy = y2 - y1
        l2 = dx * dx + dy * dy
        if l2 > 0:
            t = max(0.0, min(1.0, ((POS_OBJ_X - x1) * dx + (POS_OBJ_Y - y1) * dy) / l2))
            px = x1 + t * dx
            py = y1 + t * dy
            dist_seg = mt.sqrt((px - POS_OBJ_X) ** 2 + (py - POS_OBJ_Y) ** 2)
            if dist_seg < RADIO_OBSTACULO:
                penalizacion_radio += abs(RADIO_OBSTACULO - dist_seg) * 500.0

    if penalizacion_radio > 0:
        ptj = peso_fotos * (-100.0)
        costo = -ptj + penalizacion_radio + penalizacion_distancia + penalizacion_dmax
        COSTOS.append(costo)
        print(f"Posicion invalida: {CONTADOR} - Costo: {costo:.2f}")
        with open(RUTA_HISTORIAL, mode="a", newline="") as file:
            writer = csv.writer(file)
            writer.writerow(
                [CONTADOR, costo, 0.0, penalizacion_radio,
                 penalizacion_distancia, penalizacion_dmax, distancia_teorica, 0.0]
                + wp_guardar
            )
        return costo

    with open(RUTA_MISION, "w") as f:
        json.dump({"waypoints": wp}, f)

    DETECTOR.limpiar_fotos()
    comando = [WEBOTS_PATH, "--mode=fast", "--no-rendering", "--minimize", "--batch", RUTA_MUNDO]
    print("SIMULACION")
    subprocess.run(comando)

    with open(RUTA_REPORTE, "r") as f:
        reporte = json.load(f)
        tiempo_total = reporte["tiempo_total"]
        puntos = reporte["puntos"]

    puntaje = DETECTOR.imagenes_capturadas()
    ptj = peso_fotos * puntaje

    costo = (
        -ptj
        + penalizacion_radio
        + penalizacion_distancia
        + penalizacion_dmax
        + peso_dist * distancia_teorica
        + peso_tiempo * tiempo_total
    )
    COSTOS.append(costo)

    print(
        f"Tiempo de vuelo: {tiempo_total:.2f} , Distancia teorica: {distancia_teorica:.2f} ,"
        f" puntaje: {puntaje:.1f}, costo: {costo:.2f}"
    )

    with open(RUTA_HISTORIAL, mode="a", newline="") as file:
        writer = csv.writer(file)
        writer.writerow(
            [CONTADOR, costo, puntaje, penalizacion_radio,
             penalizacion_distancia, penalizacion_dmax, distancia_teorica, tiempo_total]
            + wp_guardar
        )

    Graficar_trayectoria(puntos, CONTADOR, costo, RUTA_HISTORIA, RADIO_MIN, RADIO_MAX)
    return costo


def _crear_restricciones_cobyla(wp_in):
    """Crea las restricciones COBYLA: anillo RADIO_MIN..RADIO_MAX en XY."""
    restricciones = []

    def radio_min(idx):
        return lambda p: (p[idx] - POS_OBJ_X) ** 2 + (p[idx + 1] - POS_OBJ_Y) ** 2 - RADIO_MIN ** 2

    def radio_max(idx):
        return lambda p: RADIO_MAX ** 2 - ((p[idx] - POS_OBJ_X) ** 2 + (p[idx + 1] - POS_OBJ_Y) ** 2)

    for j in range(0, len(wp_in), 2):
        restricciones.append({"type": "ineq", "fun": radio_min(j)})
        restricciones.append({"type": "ineq", "fun": radio_max(j)})

    return restricciones


def _inicializar_csv(wp_in):
    """Crea el archivo CSV de historial con sus encabezados."""
    encabezados = [
        "Evaluacion", "Costo", "Puntaje_YOLO", "Penalizacion_Obs",
        "Penalizacion_Dist", "Penalizacion_dmax", "Distancia_Teorica", "Tiempo_Vuelo",
    ]
    for i in range(len(wp_in) // 2):
        encabezados.extend([f"x{i}", f"y{i}", f"z{i}", f"yaw{i}"])
    with open(RUTA_HISTORIAL, mode="w", newline="") as file:
        writer = csv.writer(file)
        writer.writerow(encabezados)


def main():
    """Punto de entrada: optimiza la trayectoria del dron y lanza la simulación final."""
    _preparar_directorios()

    num_puntos = TRAY_OBJ.puntos_necesarios()
    # Tipo de trayectoria inicial. Opciones disponibles en trayectoria.py:
    #   "circular", "cuadrada", "Random", "circulo_ruido", "cuadrado_ruido"
    tipo_trayectoria = "circular"
    puntos3d = TRAY_OBJ.trayectoria_inicial(num_puntos, tipo_trayectoria)
    puntos2d = [[p[0], p[1]] for p in puntos3d]
    wp_in = np.ravel(puntos2d)

    print("Optimizando con COBYLA")

    _inicializar_csv(wp_in)
    restricciones = _crear_restricciones_cobyla(wp_in)

    resultado = minimize(
        fun_costo,
        x0=wp_in,
        method="COBYLA",
        constraints=restricciones,
        options={"maxiter": MAX_ITER, "disp": True},
    )

    print(f"\n--- COSTO FINAL: {resultado.fun:.2f} ---")

    ty_opt = np.reshape(resultado.x, (-1, 2)).tolist()
    wp_final = []
    wp_guardar_final = []
    print("RESULTADO FINAL (X, Y, Z, YAW):")
    for i, xy in enumerate(ty_opt):
        x, y = xy[0], xy[1]
        z = ALTURA_VUELO
        yaw = mt.atan2(POS_OBJ_Y - y, POS_OBJ_X - x)
        print(f"P{i}: X={x:.2f}, Y={y:.2f}, Z={z:.2f}, Yaw={yaw:.2f}")
        wp_final.append([x, y, z])
        wp_guardar_final.extend([x, y, z, yaw])

    with open(RUTA_HISTORIAL, mode="a", newline="") as file:
        writer = csv.writer(file)
        writer.writerow(["OPTIMO", resultado.fun, "", "", "", "", "", ""] + wp_guardar_final)

    graficas_finales(COSTOS, resultado, RUTA_CONVERGENCIA, RUTA_BASE, ALTURA_VUELO, RADIO_MIN, RADIO_MAX)

    with open(RUTA_MISION, "w") as f:
        json.dump({"waypoints": wp_final}, f)

    print("SIMULACION FINAL")
    subprocess.run([WEBOTS_PATH, RUTA_MUNDO])


if __name__ == "__main__":
    main()
