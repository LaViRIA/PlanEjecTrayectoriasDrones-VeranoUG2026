# Optimizador de Trayectoria — Dron Crazyflie (Webots R2025a)

## XXXI Verano de la Ciencia
## Universidad de Guanajuato, 2026

## Estudiantes participantes
- Emiliano García Pérez
- José Eduardo Yáñez Ávalos
- Javier Alfonso Hernández Gómez (U. Simón Bolivar, Colombia)
## Asesor: 
- Dr. Juan Pablo I. Ramírez Paredes

Proyecto de simulación en Robótica que optimiza, mediante **COBYLA**, la
trayectoria de un dron Crazyflie dentro de Webots R2025a con el objetivo de
**maximizar la calidad de las fotografías** que captura su cámara onboard,
evaluadas automáticamente con **YOLOv8**.

El optimizador lanza múltiples simulaciones en modo *batch* (sin renderizar),
mide la calidad de las fotos, calcula un costo combinado y ajusta los
*waypoints* hasta encontrar una ruta que respete las restricciones
geométricas del entorno (anillo de vuelo alrededor del objetivo y obstáculo
central).

---

## 1. Estructura del proyecto

```
.
├── controllers/
│   └── Controlador_principal/
│       ├── Optimizador.py            # Script principal (punto de entrada)
│       ├── Controlador_principal.py  # Controlador del dron dentro de Webots
│       ├── pid.py                    # Controladores PID (cascada)
│       ├── trayectoria.py            # Generadores de trayectorias iniciales
│       ├── yolo_detector.py          # Evaluación de fotos con YOLOv8
│       ├── graficas.py               # Gráficas de convergencia y rutas
│       └── yolov8n.pt                # Pesos del modelo YOLO
├── protos/
│   ├── Crazyflie.proto               # Definición PROTO del dron
│   └── icons/Crazyflie.png
├── worlds/
│   ├── crazyflie.wbt                 # Mundo de Webots
│   └── 10-rp_dennis_posed_004_3dm_free3d/
│       ├── rp_dennis_posed_004_30k.OBJ   # Malla 3D del objetivo (usada por Webots)
│       ├── rp_dennis_posed_004_dif.jpg   # Textura difusa del objetivo
│       └── rp_dennis_posed_004_30k.3dm   # Fuente original (Rhino 3D, no usada)
├── yolov8n.pt                        # Copia del modelo YOLO en la raíz
├── .gitignore
└── README.md
```

Durante la ejecución, el optimizador genera automáticamente (y los añade al
`.gitignore`) los siguientes archivos/carpetas:

```
Resultados/
├── historial_evaluaciones.csv        # Historial de cada evaluación de COBYLA
├── convergencia.png                  # Gráfica de convergencia del costo
├── Historial_rutas/Evaluacion_*.png  # Una imagen por evaluación
├── Ruta optimizada.png               # Ruta óptima encontrada
├── fotos_capturadas/                 # Capturas de la cámara del dron
└── fotos_debug/                      # Capturas anotadas por YOLO
mision.json                           # Misión escrita para el dron
reporte_vuelo.json                    # Reporte devuelto por la simulación
```

---

## 2. Requisitos

### Software

| Herramienta             | Versión mínima | Notas                                        |
| ----------------------- | -------------- | -------------------------------------------- |
| Webots                  | **R2025a**     | Debe estar instalado y accesible en el PATH  |
| Python                  | 3.10+          | Se recomienda 3.11                           |
| pip                     | reciente       | Para las dependencias de Python             |

### Dependencias de Python

```text
numpy
scipy
matplotlib
opencv-python
ultralytics
```

El modelo YOLO (`yolov8n.pt`) **ya está incluido** en el repositorio tanto en
la raíz como dentro de `controllers/Controlador_principal/` para que el
detector lo encuentre automáticamente sin descargas adicionales.

### Sistema operativo

Probado en Linux. La función `_buscar_webots()` de `Optimizador.py` busca
primero el ejecutable en rutas típicas de Windows (`C:\msys64\...` o
`/usr/local/webots/...`) y, si no lo encuentra, usa simplemente el comando
`webots` del PATH. Para Linux basta con que el binario esté en el `PATH`
(por ejemplo, exportando `WEBOTS_HOME=/usr/local/webots` y
`PATH=$WEBOTS_HOME/bin:$PATH`).

---

## 3. Instalación

```bash
# 1. Instalar Webots R2025a desde https://cyberbotics.com/

# 2. Crear y activar un entorno virtual (opcional pero recomendado)
python3 -m venv .venv
source .venv/bin/activate           # En Windows: .venv\Scripts\activate

# 3. Instalar dependencias
pip install numpy scipy matplotlib opencv-python ultralytics
```

---

## 4. Ejecución

El script principal **`Optimizador.py`** se ejecuta **fuera** de Webots;
es él quien invoca a Webots en modo *batch* mediante `subprocess`.

```bash
# Desde la raíz del repositorio, con el entorno virtual activo
python controllers/Controlador_principal/Optimizador.py
```

### Flujo de ejecución

1. **Genera la trayectoria inicial** con `trayectoria.py` (por defecto, una
   circunferencia alrededor del objetivo).
2. **Inicializa** `Resultados/`, `mision.json` y el CSV de historial.
3. **Optimiza con COBYLA** (SciPy) durante `MAX_ITER = 120` iteraciones.
   Por cada propuesta:
   - Evalúa restricciones geométricas (anillo `[RADIO_MIN, RADIO_MAX]`,
     distancia mínima/máxima entre *waypoints*, obstáculo central).
   - Si la ruta es inválida, registra `Posicion invalida` con su costo
     sin lanzar simulación.
   - Si la ruta es válida, escribe `mision.json`, lanza Webots en modo
     `--mode=fast --no-rendering --minimize --batch` y, al terminar, lee
     `reporte_vuelo.json`.
   - YOLOv8 evalúa la calidad de las fotos y se calcula el costo.
4. **Imprime** por consola: `Tiempo de vuelo`, `Distancia teórica`,
   `Puntaje` y `Costo`.
5. Al finalizar, **genera** `convergencia.png`, `Ruta optimizada.png` y las
   imágenes `Resultados/Historial_rutas/Evaluacion_*.png`.
6. **Ejecuta la simulación final** con Webots en modo visible (sin *batch*)
   usando la mejor ruta encontrada.

---

## 5. Configuración

Todas las constantes principales están en la cabecera de
`controllers/Controlador_principal/Optimizador.py`:

```python
POS_OBJ_X, POS_OBJ_Y = 1.0, 1.0   # Posición del objetivo en el mundo
ALTURA_VUELO       = 0.45           # Altura fija de vuelo (m)
RADIO_MIN          = 1.8            # Radio mínimo del anillo de vuelo (m)
RADIO_MAX          = 4.5            # Radio máximo del anillo de vuelo (m)
RADIO_OBSTACULO    = 1.75           # Radio del obstáculo central (m)
DIST_MIN_ENTRE_WP  = 0.5            # Distancia mínima entre waypoints (m)
DIST_MAX_ENTRE_WP  = 2.5            # Distancia máxima entre waypoints (m)
MAX_ITER           = 120            # Iteraciones máximas de COBYLA
```

Para elegir la **trayectoria inicial** se modifica la variable
`tipo_trayectoria` dentro de `main()`:

```python
# Opciones disponibles en trayectoria.py:
#   "circular"        # Circunferencia limpia alrededor del objetivo
#   "cuadrada"        # Cuadrado alrededor del objetivo
#   "Random"          # Circular con ruido aleatorio
#   "circulo_ruido"   # Circular con ruido en puntos pares
#   "cuadrado_ruido"  # Cuadrado con ruido en puntos pares
tipo_trayectoria = "circular"
```

### Función de costo (pesos)

Dentro de `fun_costo()` se pueden ajustar los pesos que controlan el
balance del optimizador:

| Variable        | Valor por defecto | Efecto                                                          |
| --------------- | ----------------- | --------------------------------------------------------------- |
| `peso_fotos`    | `3.2`             | Prioriza capturar objetos bien centrados y dimensionados.       |
| `peso_dist`     | `0.5`             | Penaliza rutas excesivamente largas.                            |
| `peso_tiempo`   | `0.2`             | Penaliza simulaciones lentas.                                   |
| `RADIO_MIN`     | `1.8`             | Anillo interior prohibido.                                      |
| `RADIO_MAX`     | `4.5`             | Anillo exterior prohibido.                                      |
| `RADIO_OBSTACULO` | `1.75`         | Proximidad al obstáculo central.                                |

El costo final es:

```
costo = -(peso_fotos * puntaje_yolo)
      + penalizacion_radio
      + penalizacion_distancia
      + penalizacion_dmax
      + peso_dist  * distancia_teorica
      + peso_tiempo * tiempo_vuelo
```

---

## 6. ¿Cómo funciona el controlador del dron?

`Controlador_principal.py` es el controlador que Webots carga al iniciar
la simulación:

1. Lee la lista de *waypoints* desde `mision.json` (escrita por el
   optimizador).
2. Construye un **spline cúbico** (`scipy.interpolate.CubicSpline`) sobre
   la ruta para que el dron se mueva con un trazo suave y sin frenadas.
3. Estima su posición con el **GPS** y la orientación con la **IMU**.
4. Aplica un **control en cascada** con `pid.py`:
   - Lazo externo: velocidades `vx`, `vy` → `pitch` y `roll` deseados.
   - Lazo interno: `pitch`, `roll` deseados → comandos de motor.
   - Lazo de altura: `z` deseado → comando vertical.
   - Lazo de guiñada: `yaw` deseado → comando diferencial.
5. Captura fotos cada `espacio_fotos = 1.0 m` y las guarda en
   `Resultados/fotos_capturadas/foto_XXXX.png`.
6. Al terminar, escribe `reporte_vuelo.json` y cierra la simulación
   (`simulationQuit`).

---

## 7. ¿Cómo evalúa YOLO la calidad de las fotos?

`yolo_detector.py` carga el modelo `yolov8n.pt` y, para cada foto,
calcula un puntaje combinando:

- **Puntaje de altura** del *bounding box* respecto a la imagen
  (óptimo cuando el objeto ocupa ~70 % de la altura).
- **Centrado horizontal** y **centrado vertical** del objeto.
- **Penalización** si la detección toca los bordes de la imagen.
- Solo se aceptan las clases `person`, `bottle`, `cup`, `vase`,
  `fire hydrant` y `sports ball` con confianza ≥ 0.4.

El puntaje final por foto es el **mejor puntaje** entre todas las
detecciones válidas. El puntaje reportado al optimizador es el
**promedio** de todas las fotos de la simulación (si no hay detecciones,
se devuelve `-5.0` por foto; si no hay fotos, `-10.0`).

Las imágenes anotadas se guardan en `Resultados/fotos_debug/`.

---

## 8. Archivos generados

| Archivo / Carpeta                          | Descripción                                                |
| ------------------------------------------ | ---------------------------------------------------------- |
| `Resultados/historial_evaluaciones.csv`    | Una fila por evaluación de COBYLA con costo, puntaje, etc. |
| `Resultados/Historial_rutas/Evaluacion_*.png` | Visualización de cada ruta evaluada.                    |
| `Resultados/convergencia.png`              | Costo mínimo y costo evaluado por iteración.               |
| `Ruta optimizada.png`                      | Mejor ruta encontrada (raíz del proyecto).                 |
| `Resultados/fotos_capturadas/foto_*.png`   | Capturas originales de la cámara del dron.                 |
| `Resultados/fotos_debug/foto_*.png`        | Capturas con anotaciones de YOLO.                          |
| `mision.json`                              | Waypoints escritos por el optimizador.                     |
| `reporte_vuelo.json`                       | Métricas devueltas por la simulación.                      |

Todos estos elementos están listados en `.gitignore` y se regeneran en
cada ejecución.

---

## 9. Solución de problemas

- **"No se encontraron imagenes"** durante una evaluación: la cámara no
  capturó fotos. Verifica que el dron esté moviéndose (los motores
  reciben velocidad) y que la simulación dure lo suficiente.
- **Webots no arranca desde Python**: comprueba que `webots` esté en el
  `PATH` o ajusta las rutas candidatas en `_buscar_webots()`.
- **El optimizador marca casi todas las evaluaciones como
  `Posicion invalida`**: revisa `RADIO_MIN`, `RADIO_MAX` y el tipo de
  trayectoria inicial; una semilla muy alejada del anillo válido genera
  penalizaciones altas.
- **YOLOv8 descarga el modelo en lugar de usar el local**: el archivo
  `yolov8n.pt` ya está en el repositorio. Si falta, descárgalo con
  `pip install ultralytics` y vuelve a ejecutar (se cacheará en
  `~/.cache`).
- **El dron no se estabiliza**: ajusta las ganancias de `pid.py`
  (`kp_vx`, `kp_vy`, `kp`, `kd`, `ki`) hasta conseguir un vuelo estable.

---

## 10. Recursos externos utilizados

- Simulador: [Webots R2025a](https://cyberbotics.com/) (Cyberbotics).
- Modelo del dron: `Crazyflie.proto` (Bitcraze, distribución oficial de
  Cyberbotics).
- Modelo 3D del objetivo: `rp_dennis_posed_004_30k.OBJ` (Renderpeople,
  muestra incluida solo con fines de prueba).
- Detección de objetos: [Ultralytics YOLOv8](https://github.com/ultralytics/ultralytics).
