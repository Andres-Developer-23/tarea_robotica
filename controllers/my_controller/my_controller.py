from controller import Supervisor, Keyboard
from sympy import Matrix, cos, sin, pi
import math

supervisor = Supervisor()
paso_tiempo = int(supervisor.getBasicTimeStep())

# ---------- Obtener nodos ----------
nodo_peaton = supervisor.getFromDef("pedestrian1")
if nodo_peaton is None:
    print("ERROR: No se encontró el nodo con DEF 'pedestrian1'")

nodo_dron = supervisor.getFromDef("drone_mosca")
if nodo_dron is None:
    print("ERROR: No se encontró el nodo con DEF del dron")

# =======================================================
#   PARÁMETROS DEL DRON
# =======================================================
altura_cabeza_peaton        = 1.8    # Altura de la cabeza del peatón (m)
radio_orbita                = 0.2    # Radio de la órbita (m)
velocidad_orbita            = 2.0    # Velocidad angular de la órbita (rad/s)
altura_extra_sobre_cabeza   = -1.3   # Ajuste vertical extra (negativo = más bajo)
velocidad_giro_dron         = 2.5    # Velocidad de rotación propia del dron (rad/s)

# ---------- Parámetros del peatón ----------
TAMANO_PASO = 0.05
PASO_ANGULO = math.pi / 36

# ---------- Activar teclado ----------
teclado = supervisor.getKeyboard()
teclado.enable(paso_tiempo)

# ---------- Funciones para mover al peatón ----------
def trasladar(nodo, dx_local, dy_local):
    campo_traslacion = nodo.getField("translation")
    pos = campo_traslacion.getSFVec3f()
    P_vieja = Matrix([pos[0], pos[1], pos[2]])

    campo_rotacion = nodo.getField("rotation")
    _, _, _, angulo = campo_rotacion.getSFRotation()

    R_z = Matrix([
        [cos(angulo), -sin(angulo), 0],
        [sin(angulo),  cos(angulo), 0],
        [          0,            0, 1]
    ])

    d_local = Matrix([dx_local, dy_local, 0])
    d_mundial = R_z * d_local
    P_nueva = P_vieja + d_mundial

    campo_traslacion.setSFVec3f([
        float(P_nueva[0]),
        float(P_nueva[1]),
        float(P_nueva[2])
    ])

def rotar_z(nodo, delta_angulo):
    campo_rotacion = nodo.getField("rotation")
    _, _, _, angulo_actual = campo_rotacion.getSFRotation()
    campo_rotacion.setSFRotation([0, 0, 1, angulo_actual + delta_angulo])

# ---------- Instrucciones en consola ----------
print("=== Control de teclado ===")
print("↑ / ↓  → Mover adelante / atrás    (eje X local)")
print("← / →  → Mover izquierda / derecha (eje Y local)")
print("Q / E  → Rotar antihorario / horario (alrededor de Z)")
print("==========================")
print("Dron orbitando y girando sobre sí mismo")

# ---------- Bucle principal ----------
while supervisor.step(paso_tiempo) != -1:

    # 1. Control del peatón por teclado
    tecla = teclado.getKey()
    if nodo_peaton is not None and tecla != -1:
        if tecla == Keyboard.UP:
            trasladar(nodo_peaton, TAMANO_PASO, 0.0)
        elif tecla == Keyboard.DOWN:
            trasladar(nodo_peaton, -TAMANO_PASO, 0.0)
        elif tecla == Keyboard.LEFT:
            trasladar(nodo_peaton, 0.0, TAMANO_PASO)
        elif tecla == Keyboard.RIGHT:
            trasladar(nodo_peaton, 0.0, -TAMANO_PASO)
        elif tecla == ord('Q'):
            rotar_z(nodo_peaton, PASO_ANGULO)   # antihorario
        elif tecla == ord('E'):
            rotar_z(nodo_peaton, -PASO_ANGULO)  # horario

    # 2. Mover el dron (órbita + giro propio)
    if nodo_peaton is not None and nodo_dron is not None:
        pos_peaton = nodo_peaton.getField("translation").getSFVec3f()
        px = pos_peaton[0]
        py = pos_peaton[1]
        pz = pos_peaton[2]

        centro_orbita_x = px
        centro_orbita_y = py
        centro_orbita_z = pz + altura_cabeza_peaton

        t = supervisor.getTime()
        desplazamiento_x = radio_orbita * math.cos(velocidad_orbita * t)
        desplazamiento_y = radio_orbita * math.sin(velocidad_orbita * t)

        pos_dron_x = centro_orbita_x + desplazamiento_x
        pos_dron_y = centro_orbita_y + desplazamiento_y
        pos_dron_z = centro_orbita_z + altura_extra_sobre_cabeza

        # Traslación del dron
        nodo_dron.getField("translation").setSFVec3f([pos_dron_x, pos_dron_y, pos_dron_z])

        # Rotación del dron sobre su propio eje Z
        angulo_giro_dron = velocidad_giro_dron * t
        nodo_dron.getField("rotation").setSFRotation([0, 0, 1, angulo_giro_dron])