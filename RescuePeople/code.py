import WebGUI
import HAL
import Frequency
import cv2
import math
import numpy as np


# CONFIGURACIÓN GENERAL

TAKEOFF_HEIGHT = 3.0
POSITION_TOLERANCE = 0.5
EARTH_RADIUS = 6371000.0

# Dimensiones de la zona de búsqueda
SEARCH_WIDTH = 34.0
SEARCH_HEIGHT = 12.0
LANE_SPACING = 2.0

# Configuración del mapa
MAP_WIDTH = 320
MAP_HEIGHT = 240
MAP_SCALE = 7.0

# Parámetros para localizar y distinguir supervivientes
CAMERA_HFOV = 60.0
MERGE_RADIUS = 1.25
MIN_OBSERVATIONS = 3

# Cargamos el clasificador proporcionado por Unibotics
CASCADE_PATH = "/resources/exercises/rescue_people/haarcascade_frontalface_default.xml"

face_detector = cv2.CascadeClassifier(CASCADE_PATH)
detector_ready = not face_detector.empty()


# CONVERSIÓN DE COORDENADAS

def dms_to_decimal(degrees, minutes, seconds, direction):

    # Convertimos las coordenadas GPS a grados decimales
    value = degrees + minutes / 60 + seconds / 3600

    if direction in ("S", "W"):
        value = -value

    return value


def gps_to_local(origin_lat, origin_lon, target_lat, target_lon):

    # Calculamos las diferencias angulares
    delta_lat = math.radians(target_lat - origin_lat)
    delta_lon = math.radians(target_lon - origin_lon)

    mean_lat = math.radians((origin_lat + target_lat) / 2)

    # Convertimos las diferencias a metros
    north = EARTH_RADIUS * delta_lat
    east = EARTH_RADIUS * delta_lon * math.cos(mean_lat)

    # Sistema ENU comprobado en Gazebo
    return east, north


# PLANIFICACIÓN DE LA TRAYECTORIA

def generate_search_path(center_x, center_y, width, height, spacing):

    waypoints = []

    min_x = center_x - width / 2
    max_x = center_x + width / 2
    min_y = center_y - height / 2

    intervals = math.ceil(height / spacing)
    actual_spacing = height / intervals

    # Alternamos el sentido de cada pasada para formar el zigzag
    for i in range(intervals + 1):

        y = min_y + i * actual_spacing

        if i % 2 == 0:
            waypoints.extend([(min_x, y), (max_x, y)])
        else:
            waypoints.extend([(max_x, y), (min_x, y)])

    return waypoints


def calculate_distance(position, target):

    # Distancia horizontal entre dos posiciones
    return math.hypot(
        target[0] - position[0],
        target[1] - position[1]
    )


# REPRESENTACIÓN DEL MAPA

def world_to_map(x, y):

    # Centramos el mapa en la zona de búsqueda ajustada
    px = int(160 + (x - search_center_x) * MAP_SCALE)
    py = int(145 - (y - search_center_y) * MAP_SCALE)

    return px, py


def draw_text(image, text, x, y, color=(255, 255, 255)):

    cv2.putText(image, text, (x, y),
                cv2.FONT_HERSHEY_SIMPLEX, 0.35,
                color, 1, cv2.LINE_AA)


def draw_map(position, state, target, waypoint_index,
             trajectory, survivors):

    # Creamos el mapa con fondo oscuro
    image = np.full((MAP_HEIGHT, MAP_WIDTH, 3),
                    (28, 22, 18), dtype=np.uint8)

    # Dibujamos una cuadrícula cada dos metros
    for x in range(6, MAP_WIDTH, 14):
        cv2.line(image, (x, 55), (x, 240), (48, 42, 38), 1)

    for y in range(61, MAP_HEIGHT, 14):
        cv2.line(image, (0, y), (320, y), (48, 42, 38), 1)

    # Trayectoria planificada en gris
    for i in range(len(waypoints) - 1):

        start = world_to_map(*waypoints[i])
        end = world_to_map(*waypoints[i + 1])

        cv2.line(image, start, end, (105, 105, 105), 1)

    # Trayectoria recorrida en azul
    if len(trajectory) > 1:

        points = np.array(
            [world_to_map(*point) for point in trajectory],
            dtype=np.int32
        )

        cv2.polylines(image, [points], False,
                      (255, 150, 40), 2)

    # Centro de la zona de búsqueda
    center = world_to_map(center_x, center_y)

    cv2.drawMarker(image, center, (255, 255, 255),
                   cv2.MARKER_CROSS, 10, 1)

    # Siguiente punto de navegación
    cv2.circle(image, world_to_map(*target),
               4, (0, 255, 255), -1)

    # Posición actual del dron
    drone = world_to_map(position[0], position[1])

    cv2.circle(image, drone, 5, (0, 255, 0), -1)
    cv2.circle(image, drone, 7, (255, 255, 255), 1)

    # Mostramos únicamente los supervivientes confirmados
    confirmed = [person for person in survivors if person["id"]]

    for person in confirmed:

        x, y = world_to_map(*person["position"])

        cv2.circle(image, (x, y), 3, (0, 0, 255), -1)
        draw_text(image, person["id"], x + 4, y - 4)

    # Panel superior de información
    cv2.rectangle(image, (0, 0), (319, 54),
                  (15, 15, 15), -1)

    if state == "SEARCHING":
        current_wp = waypoint_index + 1
    elif state in ("RETURNING", "LANDING", "FINISHED"):
        current_wp = len(waypoints)
    else:
        current_wp = 0

    progress = 100 * waypoint_index / len(waypoints)

    draw_text(image, f"MISSION: {state}",
              6, 14, (0, 255, 0))

    draw_text(image, f"WP: {current_wp}/{len(waypoints)}",
              215, 14, (0, 255, 255))

    draw_text(image,
              f"X: {position[0]:.1f} Y: {position[1]:.1f} Z: {position[2]:.1f}",
              6, 29)

    draw_text(image, f"FOUND: {len(confirmed)}",
              220, 29, (0, 255, 255))

    # Barra de progreso
    cv2.rectangle(image, (6, 38), (254, 46),
                  (65, 65, 65), -1)

    if progress > 0:

        end = 6 + int(248 * progress / 100)

        cv2.rectangle(image, (6, 38), (end, 46),
                      (0, 200, 100), -1)

    draw_text(image, f"{progress:.0f}%", 263, 46)

    # Información del último superviviente observado
    if confirmed:

        last = max(confirmed, key=lambda person: person["seen"])
        x, y = last["position"]

        text = (
            f"{last['id']}  X: {x:.2f}  Y: {y:.2f} m"
            f"  Obs: {last['count']}"
        )

        draw_text(image, text, 6, 235)

    if not detector_ready:
        draw_text(image, "CASCADE ERROR", 6, 235, (0, 0, 255))

    return image


# DETECCIÓN FACIAL

def detect_faces(image):

    height, width = image.shape[:2]

    # Diferenciamos las posibles caras del agua mediante el color
    delta = image[:, :, 2].astype(np.int16) - image[:, :, 0]

    # Comprobamos el orden de los canales de la imagen
    if np.median(delta[::8, ::8]) > 0:
        delta = -delta
        image = image[:, :, ::-1]

    # Generamos la máscara de regiones candidatas
    mask = (delta > 6).astype(np.uint8)

    # Eliminamos pequeños grupos de píxeles aislados
    kernel = np.ones((3, 3), np.uint8)

    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)

    # Obtenemos las regiones conectadas
    stats = cv2.connectedComponentsWithStats(mask)[2]

    gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)

    results = []

    for x, y, w, h, area in stats[1:]:

        # Descartamos regiones demasiado pequeñas
        if area < 80 or min(w, h) < 9:
            continue

        cx = x + w / 2
        cy = y + h / 2

        # Normalizamos el tamaño de la región
        scale = 82 / max(w, h)

        # Probamos distintas orientaciones de la cara
        for angle in range(0, 360, 30):

            matrix = cv2.getRotationMatrix2D(
                (cx, cy), angle, scale
            )

            # Centramos la región en una imagen de 128x128
            matrix[:, 2] += [64 - cx, 64 - cy]

            patch = cv2.warpAffine(
                gray, matrix, (128, 128),
                borderMode=cv2.BORDER_REPLICATE
            )

            # Aplicamos Haar Cascade sobre la región candidata
            boxes = face_detector.detectMultiScale(
                patch,
                scaleFactor=1.05,
                minNeighbors=3,
                minSize=(28, 28),
                maxSize=(104, 104)
            )

            for u, v, a, b in boxes:

                # Comprobamos que la cara esté cerca del centro
                if (
                    abs(u + a / 2 - 64) > 20 or
                    abs(v + b / 2 - 64) > 20
                ):
                    continue

                corners = np.float32([[
                    [u, v],
                    [u + a, v],
                    [u + a, v + b],
                    [u, v + b]
                ]])

                # Recuperamos las coordenadas originales
                inverse = cv2.invertAffineTransform(matrix)
                points = cv2.transform(corners, inverse)[0]

                # Descartamos caras incompletas
                if (
                    (points < 0).any() or
                    (points >= [width, height]).any()
                ):
                    continue

                results.append(points.astype(np.int32))
                break

            else:
                continue

            # Evitamos detectar una cara en varias rotaciones
            break

    return results


# LOCALIZACIÓN DE SUPERVIVIENTES

def estimate_position(corners, shape, position, yaw):

    # Calculamos el centro de la cara en la imagen
    height, width = shape[:2]
    u, v = corners.mean(axis=0)

    # Estimamos la distancia focal de la cámara
    focal = width / (2 * math.tan(math.radians(CAMERA_HFOV) / 2))

    # Convertimos las distancias en píxeles a metros
    meters_per_pixel = float(position[2]) / focal

    forward = (height / 2 - float(v)) * meters_per_pixel
    left = (width / 2 - float(u)) * meters_per_pixel

    # Adaptamos el desplazamiento a la orientación del dron
    x = position[0] + forward * math.cos(yaw) - left * math.sin(yaw)
    y = position[1] + forward * math.sin(yaw) + left * math.cos(yaw)

    return float(x), float(y)


def register_faces(faces, shape, position, yaw, frame, survivors):

    # Eliminamos candidatos antiguos que no se han confirmado
    survivors[:] = [
        person for person in survivors
        if person["id"] or frame - person["seen"] <= 12
    ]

    # Estimamos la posición de cada cara detectada
    points = [
        estimate_position(face, shape, position, yaw)
        for face in faces
    ]

    # Calculamos las distancias a los registros existentes
    pairs = sorted(
        (calculate_distance(point, person["position"]), i, j)
        for i, point in enumerate(points)
        for j, person in enumerate(survivors)
    )

    matches = {}
    used = set()

    # Asociamos cada detección al registro más cercano disponible
    for distance, i, j in pairs:

        if distance > MERGE_RADIUS:
            break

        if i not in matches and j not in used:
            matches[i] = survivors[j]
            used.add(j)

    labels = []

    for i, point in enumerate(points):

        if i in matches:

            person = matches[i]
            person["count"] += 1

            n = person["count"]

            # Actualizamos la posición mediante la media acumulada
            person["position"] = tuple(
                old + (new - old) / n
                for old, new in zip(person["position"], point)
            )

            person["seen"] = frame

        else:

            # Creamos un nuevo candidato
            person = {
                "id": None,
                "position": point,
                "count": 1,
                "seen": frame
            }

            survivors.append(person)

        # Confirmamos la persona tras varias observaciones
        if not person["id"] and person["count"] >= MIN_OBSERVATIONS:

            number = 1 + sum(bool(p["id"]) for p in survivors)

            person["id"] = f"P{number}"

        labels.append(person["id"] or "VERIFYING")

    return labels


# INICIALIZACIÓN DE LA MISIÓN

# Coordenadas GPS del barco
boat_lat = dms_to_decimal(40, 16, 48.2, "N")
boat_lon = dms_to_decimal(3, 49, 3.5, "W")

# Coordenadas aproximadas de los supervivientes
rescue_lat = dms_to_decimal(40, 16, 47.23, "N")
rescue_lon = dms_to_decimal(3, 49, 1.78, "W")

center_x, center_y = gps_to_local(
    boat_lat, boat_lon,
    rescue_lat, rescue_lon
)

# Ajustamos la zona de búsqueda tras observar
# la distribución de los supervivientes
search_center_x = center_x - 7.0
search_center_y = center_y - 4.0

# Generamos el recorrido alrededor del centro ajustado
waypoints = generate_search_path(
    search_center_x, search_center_y,
    SEARCH_WIDTH, SEARCH_HEIGHT, LANE_SPACING
)

import time

# Inicializamos las variables de la misión
HOME = (0.0, 0.0)

state = "TAKEOFF"
target = (center_x, center_y)

waypoint_index = 0
frame = 0

trajectory = []
survivors = []
annotations = []

previous_image = None
last_point = HOME

# Variables para evaluar el rendimiento
distance_m = 0.0
started = time.monotonic()
elapsed = 0.0


# RESUMEN FINAL DE LA MISIÓN

def draw_summary():

    # Creamos el panel de resultados
    panel = np.full(
        (240, 320, 3),
        (28, 22, 18),
        dtype=np.uint8
    )

    green = (0, 255, 0)
    yellow = (0, 255, 255)

    # Ordenamos los supervivientes por identificador
    people = sorted(
        (p for p in survivors if p["id"]),
        key=lambda p: int(p["id"][1:])
    )

    # Convertimos el tiempo transcurrido a minutos y segundos
    minutes, seconds = divmod(int(elapsed), 60)

    draw_text(
        panel,
        "MISSION COMPLETE   |   LANDED",
        8, 17, green
    )

    draw_text(
        panel,
        f"Found: {len(people)}    WP: {waypoint_index}/{len(waypoints)}    100%",
        8, 36
    )

    draw_text(
        panel,
        f"Real time: {minutes:02d}:{seconds:02d}    XY: {distance_m:.1f} m",
        8, 54
    )

    # Separamos la información general de las coordenadas
    cv2.line(
        panel,
        (8, 64),
        (312, 64),
        (100, 100, 100),
        1
    )

    # Cabecera de la tabla
    columns = (8, 60, 148, 248)
    headers = ("ID", "X (m)", "Y (m)", "Obs")

    for x, title in zip(columns, headers):
        draw_text(panel, title, x, 81, yellow)

    # Si hay más de ocho registros, alternamos las páginas
    pages = max(1, math.ceil(len(people) / 8))

    page = int(
        (time.monotonic() - started - elapsed) / 5
    ) % pages

    visible_people = people[page * 8:page * 8 + 8]

    # Mostramos las coordenadas y observaciones de cada persona
    for i, person in enumerate(visible_people):

        x, y = person["position"]

        values = (
            person["id"],
            f"{x:.2f}",
            f"{y:.2f}",
            str(person["count"])
        )

        for column, value in zip(columns, values):
            draw_text(panel, value, column, 99 + i * 19)

    return panel


# INICIO DEL VUELO

# Comprobamos que el clasificador se haya cargado correctamente
if not detector_ready:
    raise RuntimeError(
        "No se ha podido cargar el clasificador Haar"
    )

# Despegamos desde la plataforma del barco
HAL.takeoff(TAKEOFF_HEIGHT)


# BUCLE PRINCIPAL

while True:

    Frequency.tick(20)

    # Al finalizar mantenemos visibles los resultados
    if state == "FINISHED":

        WebGUI.showLeftImage(draw_summary())
        WebGUI.showImage(final_map)

        continue

    position = HAL.get_position()

    # Esperamos a disponer de una posición válida
    if position is None:
        continue

    point = tuple(map(float, position[:2]))

    distance = calculate_distance(point, target)

    # Calculamos la distancia horizontal recorrida
    # Ignoramos pequeños desplazamientos debidos a oscilaciones
    step = calculate_distance(point, last_point)

    if step >= 0.10:

        distance_m += step
        last_point = point

    # ESTADO 1: DESPEGUE

    if state == "TAKEOFF":

        # Esperamos a alcanzar la altura de vuelo
        if abs(position[2] - TAKEOFF_HEIGHT) < 0.2:

            state = "NAVIGATING"

    # ESTADOS DE NAVEGACIÓN

    elif state in ("NAVIGATING", "SEARCHING", "RETURNING"):

        # Enviamos al dron las coordenadas del objetivo actual
        HAL.set_cmd_pos(
            target[0],
            target[1],
            TAKEOFF_HEIGHT,
            0.0
        )

        # ESTADO 2: DESPLAZAMIENTO A LA ZONA DE BÚSQUEDA

        if (
            state == "NAVIGATING" and
            distance < POSITION_TOLERANCE
        ):

            state = "SEARCHING"
            target = waypoints[0]

        # ESTADO 3: BÚSQUEDA EN ZIGZAG

        elif state == "SEARCHING":

            # Guardamos un punto del recorrido cada 25 centímetros
            if (
                not trajectory or
                calculate_distance(point, trajectory[-1]) >= 0.25
            ):

                trajectory.append(point)

            # Comprobamos si hemos alcanzado el punto actual
            if distance < POSITION_TOLERANCE:

                waypoint_index += 1

                if waypoint_index < len(waypoints):

                    target = waypoints[waypoint_index]

                else:

                    # Una vez completado el recorrido,
                    # iniciamos el regreso al barco
                    target = HOME
                    state = "RETURNING"

        # ESTADO 4: REGRESO AL BARCO

        elif state == "RETURNING" and distance < 0.20:

            # Comprobamos que el dron esté centrado
            # y prácticamente detenido antes de aterrizar
            velocity = HAL.get_velocity()

            if (
                velocity is not None and
                math.hypot(*velocity[:2]) < 0.15
            ):

                state = "LANDING"
                HAL.land()

    # ESTADO 5: ATERRIZAJE

    elif state == "LANDING" and HAL.get_landed_state() == 1:

        # Detenemos el cronómetro cuando se confirma el aterrizaje
        elapsed = time.monotonic() - started

        distance_m += calculate_distance(point, last_point)

        state = "FINISHED"

        # Conservamos el mapa con todos los supervivientes
        final_map = draw_map(
            position,
            state,
            target,
            waypoint_index,
            trajectory,
            survivors
        )

        continue

    # PROCESAMIENTO DE LA CÁMARA INFERIOR

    image = HAL.get_ventral_image()

    if image is not None:

        display = image.copy()

        # Solo buscamos personas durante la exploración
        if state == "SEARCHING":

            yaw = HAL.get_yaw()

            # Evitamos procesar fotogramas repetidos
            if yaw is not None and not np.array_equal(
                previous_image, image
            ):

                frame += 1
                previous_image = image.copy()

                # Detectamos las caras de los supervivientes
                faces = detect_faces(image)

                # Registramos las posiciones evitando duplicados
                labels = register_faces(
                    faces,
                    image.shape,
                    position,
                    yaw,
                    frame,
                    survivors
                )

                annotations = list(zip(faces, labels))

            # Dibujamos las detecciones y sus identificadores
            for corners, label in annotations:

                if label == "VERIFYING":
                    color = (0, 255, 255)
                else:
                    color = (0, 255, 0)

                cv2.polylines(
                    display,
                    [corners],
                    True,
                    color,
                    2
                )

                x, y = corners.min(axis=0)

                draw_text(
                    display,
                    label,
                    max(0, int(x)),
                    max(16, int(y) - 5),
                    color
                )

        WebGUI.showImage(display)

    # ACTUALIZACIÓN DEL MAPA

    panel = draw_map(
        position,
        state,
        target,
        waypoint_index,
        trajectory,
        survivors
    )

    # Durante el regreso mostramos la distancia al barco
    if state in ("RETURNING", "LANDING"):

        draw_text(
            panel,
            f"Boat: {distance:.1f} m",
            8, 72
        )

    WebGUI.showLeftImage(panel)